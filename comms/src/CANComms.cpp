#include "Telemetry.hpp"
#include <CANComms.hpp>
#include <stdexcept>

/****************************************************************
 * PUBLIC CLASS METHOD IMPLEMENTATIONS
 ****************************************************************/
comms::CANComms::CANComms(const std::string &device_name, const std::string &dbc_file_path) : _device_name(device_name) {
#if !HOOTL_ENABLED
    if (_init( dbc_file_path) < 0) {
        spdlog::error("Failed to initialize CAN communications");
    }
#endif
}

comms::CANComms::~CANComms() {
    _running = false;
    if (_reader_thread.joinable()) {
        _reader_thread.join();
    }
    _close_socket();
}

void comms::CANComms::send_message(std::shared_ptr<google::protobuf::Message> message) {
#if HOOTL_ENABLED
    comms::SimComms::instance().send_message(message);
#else
    if (!_codec || !message) {
        return;
    }

    can_frame frame{};
    int return_code = _codec->encode(*message, &frame);
    if (return_code < 0) {
        spdlog::error("[{}] Failed to encode CAN frame", _device_name);
        return;
    }

    ssize_t nbytes = write(_socket, &frame, sizeof(struct can_frame));
    if (nbytes < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            uint64_t drops = _tx_drop_count.fetch_add(1, std::memory_order_relaxed) + 1;
            if ((drops & 0xFF) == 0) {  
                spdlog::warn("[{}] CAN TX queue full, total drops: {}", _device_name, drops);
            }
        } else {
            _tx_error_count.fetch_add(1, std::memory_order_relaxed);
            spdlog::error("[{}] CAN write failed: {}", _device_name, strerror(errno));
        }
    } else if (static_cast<size_t>(nbytes) != sizeof(struct can_frame)) {
        spdlog::warn("[{}] Partial CAN write: {} of {} bytes", _device_name, nbytes, sizeof(struct can_frame));
    }
#endif
}

/****************************************************************
 * PRIVATE CLASS METHOD IMPLEMENTATIONS
 ****************************************************************/
int comms::CANComms::_init( const std::string &dbc_file_path) {
    // Initialize the CAN socket
    spdlog::info("Beginning CAN initialization for device {}", _device_name);
    struct sockaddr_can addr;
    struct ifreq ifr;

    _socket = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (_socket < 0) {
        spdlog::error("Failed to create CAN socket: {}", strerror(errno));
        return -1;
    }

    if (_device_name.size() >= IFNAMSIZ) {
        spdlog::error("CAN device name {} is too long", _device_name);
        _close_socket();
        return -1;
    }
    strcpy(ifr.ifr_name, _device_name.c_str());
    if (ioctl(_socket, SIOCGIFINDEX, &ifr) < 0) {
        spdlog::error("Failed to get interface index for {}: {}", _device_name, strerror(errno));
        _close_socket();
        return -1;
    }

    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(_socket, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        spdlog::error("Failed to bind CAN socket: {}", strerror(errno));
        _close_socket();
        return -1;
    }

    // Make socket non-blocking
    int flags = fcntl(_socket, F_GETFL, 0);
    if (flags < 0 || fcntl(_socket, F_SETFL, flags | O_NONBLOCK) < 0) {
        spdlog::error("Failed to set CAN socket non-blocking: {}", strerror(errno));
        _close_socket();
        return -1;
    }

    // Set up DBC parsing
    std::ifstream idbc(dbc_file_path.c_str());
    if (!idbc.is_open()) {
        spdlog::error("Failed to open DBC file: {}", dbc_file_path);
        _close_socket();
        return -1;
    }
    _codec = CANCodec::from_dbc(idbc);
    if (!_codec) {
        spdlog::error("Failed to parse DBC file: {}", dbc_file_path);
        _close_socket();
        return -1;
    }

    // Spawn reader thread
    _running = true;
    _reader_thread = std::thread(&comms::CANComms::_receive_handler, this);

    spdlog::info("Successfully initialized CAN driver {}", _device_name);
    return 0;
}

void comms::CANComms::_close_socket() {
    if (_socket >= 0) {
        close(_socket);
        _socket = -1;
    }
}

void comms::CANComms::_receive_handler() {
    int nbytes;
    uint64_t read_errors = 0;

    while(_running) {
        nbytes = read(_socket, &_frame, sizeof(can_frame));

        if (nbytes < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }

            // Something is actually wrong (like the interface going down), so back off instead of
            // spinning on read and only log the first error and then every 100th
            if ((read_errors++ % 100) == 0) {
                spdlog::error("[{}] CAN read failed: {} ({} errors so far)", _device_name, strerror(errno), read_errors);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        if (nbytes < (ssize_t)sizeof(struct can_frame)) {
            spdlog::warn("[{}] Incomplete CAN frame: {} of {} bytes", _device_name, nbytes, sizeof(struct can_frame));
            continue;
        }

        auto dmsg = _codec->decode(_frame);
        if (dmsg) {
            core::log(dmsg);
            core::StateTracker::instance().handle_receive_protobuf_message(dmsg);
        }
    }
}

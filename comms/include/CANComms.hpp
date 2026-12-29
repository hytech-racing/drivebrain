#pragma once

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <chrono>
#include <thread>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <fstream> 
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <errno.h>
#include <atomic> 
#include <fcntl.h>

#include "ht_can.pb.h"
#include "hytech_msgs.pb.h"

#include <CANCodec.hpp>

#if HOOTL_ENABLED
#include "SimComms.hpp"
#endif

#include <FoxgloveServer.hpp>
#include <MCAPLogger.hpp>


namespace comms {

class CANComms {

    public: 

        /**
         * Initializes a new can socket communications interface with the specified device name. 
         * 
         * @param device_name the name of the can device trying to be initialized
         * @param dbc_file_path the file path for the dbc 
         */
        CANComms(const std::string &device_name, const std::string &dbc_file_path);

        /**
         * Stops the receive thread and closes the socket.
         */
        ~CANComms();

        /**
         * Sends a prootbuf message over CAN
         * 
         * @param message the message to be sent
         */
        void send_message(std::shared_ptr<google::protobuf::Message> message);

    private: 

        /* Atomics */
        std::atomic<uint64_t> _tx_drop_count{0};
        std::atomic<uint64_t> _tx_error_count{0};

        /**
         * Receive handler that runs until the interface is destructed
         */
        void _receive_handler(); 

        /**
         * Initializes the can interface, invoked by constructor. 
         * 
         * @return 0 if successful, negative error code on failure
         */
        int _init(const std::string &dbc_file_path); 

        /**
         * Closes the socket if it's open and marks it closed, so it can't be closed twice
         */
        void _close_socket();

    private:
        int _socket = -1;
        can_frame _frame;
        std::thread _reader_thread;
        std::atomic<bool> _running{false};
        std::unique_ptr<CANCodec> _codec;
        std::string _device_name;
};

}

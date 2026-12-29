#pragma once

#include <linux/can.h>

#include <istream>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <dbcppp/Network.h>
#include <google/protobuf/message.h>

namespace comms {

/**
 * Converts between raw CAN frames and protobuf messages using a DBC file. Each DBC message
 * maps to the protobuf message "hytech.<lowercase dbc message name>", and each signal maps to
 * the protobuf field with the same name.
 *
 * All the DBC to protobuf lookups are done once when the codec is built, so after that the
 * mappings are read only. That way encode() can be called from any thread while the CAN
 * receive thread is decoding.
 */
class CANCodec {

    public:

        /**
         * Parses a DBC and builds the DBC to protobuf mappings
         *
         * @param dbc the DBC file contents
         * @return the codec, or nullptr if the DBC couldn't be parsed
         */
        static std::unique_ptr<CANCodec> from_dbc(std::istream &dbc);

        /**
         * Decodes a frame into its protobuf message. Only call this from one thread (the CAN
         * receive thread), since it keeps track of which unknown IDs it has already warned about.
         *
         * @param frame the frame read off the bus
         * @return the decoded message, or nullptr if the frame should be skipped (error/remote
         *         frames, or IDs that aren't in the DBC or have no protobuf message)
         */
        std::shared_ptr<google::protobuf::Message> decode(const can_frame &frame);

        /**
         * Encodes a protobuf message into a CAN frame. Safe to call from any thread.
         *
         * @param message the message to send, its type has to be in the DBC
         * @param frame the frame to fill in
         * @return 0 on success, -EINVAL if the message isn't in the DBC
         */
        int encode(const google::protobuf::Message &message, can_frame *frame) const;

        /**
         * The ID a frame is looked up by in the DBC. Error and remote request frames return
         * nullopt since they don't carry DBC data.
         */
        static std::optional<uint64_t> dbc_id(const can_frame &frame);

    private:

        /* A DBC signal and the protobuf field it's stored in */
        struct SignalMapping_s {
            const dbcppp::ISignal *signal;
            const google::protobuf::FieldDescriptor *field;
        };

        /* Everything needed to encode or decode one DBC message */
        struct MessageMapping_s {
            const dbcppp::IMessage *dbc_message;
            const google::protobuf::Message *prototype; // nullptr if there's no protobuf message for it
            const dbcppp::ISignal *mux_signal;
            std::vector<SignalMapping_s> signals;
        };

        explicit CANCodec(std::unique_ptr<dbcppp::INetwork> net);

        std::unique_ptr<dbcppp::INetwork> _net;
        std::unordered_map<uint64_t, MessageMapping_s> _messages;
        std::unordered_map<std::string, uint64_t> _names_to_can_id;

        /* Only touched by decode() on the receive thread */
        std::unordered_set<uint64_t> _warned_ids;
};

}

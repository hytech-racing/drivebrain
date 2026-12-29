#include <CANCodec.hpp>

#include <algorithm>
#include <cerrno>
#include <cmath>

#include <google/protobuf/descriptor.h>
#include <spdlog/spdlog.h>

/****************************************************************
 * HELPER METHODS
 ****************************************************************/
static std::string string_to_lowercase(std::string input_string) {
    std::transform(input_string.begin(), input_string.end(), input_string.begin(),
                   [](unsigned char c){ return std::tolower(c); });

    return input_string;
}

/* Sets a protobuf field from a decoded physical value */
static void set_field(google::protobuf::Message &message, const google::protobuf::FieldDescriptor *field, double value) {
    const google::protobuf::Reflection *reflection = message.GetReflection();

    // Rounding instead of truncating, so a scaled value like 2.9999999 becomes 3 and not 2
    switch (field->cpp_type()) {
        case google::protobuf::FieldDescriptor::CPPTYPE_ENUM:
            reflection->SetEnumValue(&message, field, static_cast<int>(std::lround(value)));
            break;
        case google::protobuf::FieldDescriptor::CPPTYPE_FLOAT:
            reflection->SetFloat(&message, field, static_cast<float>(value));
            break;
        case google::protobuf::FieldDescriptor::CPPTYPE_DOUBLE:
            reflection->SetDouble(&message, field, value);
            break;
        case google::protobuf::FieldDescriptor::CPPTYPE_BOOL:
            reflection->SetBool(&message, field, value != 0.0);
            break;
        case google::protobuf::FieldDescriptor::CPPTYPE_INT32:
            reflection->SetInt32(&message, field, static_cast<int32_t>(std::llround(value)));
            break;
        case google::protobuf::FieldDescriptor::CPPTYPE_INT64:
            reflection->SetInt64(&message, field, static_cast<int64_t>(std::llround(value)));
            break;
        case google::protobuf::FieldDescriptor::CPPTYPE_UINT32:
            reflection->SetUInt32(&message, field, static_cast<uint32_t>(std::llround(value)));
            break;
        case google::protobuf::FieldDescriptor::CPPTYPE_UINT64:
            reflection->SetUInt64(&message, field, static_cast<uint64_t>(std::llround(value)));
            break;
        default:
            break;
    }
}

/* Reads a protobuf field as a physical value to encode */
static double get_field(const google::protobuf::Message &message, const google::protobuf::FieldDescriptor *field) {
    const google::protobuf::Reflection *reflection = message.GetReflection();

    switch (field->cpp_type()) {
        case google::protobuf::FieldDescriptor::CPPTYPE_ENUM:
            return reflection->GetEnumValue(message, field);
        case google::protobuf::FieldDescriptor::CPPTYPE_FLOAT:
            return reflection->GetFloat(message, field);
        case google::protobuf::FieldDescriptor::CPPTYPE_DOUBLE:
            return reflection->GetDouble(message, field);
        case google::protobuf::FieldDescriptor::CPPTYPE_BOOL:
            return reflection->GetBool(message, field) ? 1.0 : 0.0;
        case google::protobuf::FieldDescriptor::CPPTYPE_INT32:
            return reflection->GetInt32(message, field);
        case google::protobuf::FieldDescriptor::CPPTYPE_INT64:
            return static_cast<double>(reflection->GetInt64(message, field));
        case google::protobuf::FieldDescriptor::CPPTYPE_UINT32:
            return reflection->GetUInt32(message, field);
        case google::protobuf::FieldDescriptor::CPPTYPE_UINT64:
            return static_cast<double>(reflection->GetUInt64(message, field));
        default:
            return 0.0;
    }
}

/* Numeric and bool fields are the only ones a CAN signal can be stored in */
static bool is_supported_field(const google::protobuf::FieldDescriptor *field) {
    if (field->is_repeated()) {
        return false;
    }
    switch (field->cpp_type()) {
        case google::protobuf::FieldDescriptor::CPPTYPE_STRING:
        case google::protobuf::FieldDescriptor::CPPTYPE_MESSAGE:
            return false;
        default:
            return true;
    }
}

/****************************************************************
 * PUBLIC CLASS METHOD IMPLEMENTATIONS
 ****************************************************************/
std::unique_ptr<comms::CANCodec> comms::CANCodec::from_dbc(std::istream &dbc) {
    std::unique_ptr<dbcppp::INetwork> net = dbcppp::INetwork::LoadDBCFromIs(dbc);
    if (!net) {
        return nullptr;
    }
    return std::unique_ptr<CANCodec>(new CANCodec(std::move(net)));
}

std::optional<uint64_t> comms::CANCodec::dbc_id(const can_frame &frame) {
    if (frame.can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG)) {
        return std::nullopt;
    }

    // DBC files store extended IDs with bit 31 set, which is the same bit as CAN_EFF_FLAG,
    // so extended frames keep that bit and standard frames only keep their 11 bit ID
    if (frame.can_id & CAN_EFF_FLAG) {
        return frame.can_id & (CAN_EFF_FLAG | CAN_EFF_MASK);
    }
    return frame.can_id & CAN_SFF_MASK;
}

std::shared_ptr<google::protobuf::Message> comms::CANCodec::decode(const can_frame &frame) {
    std::optional<uint64_t> id = dbc_id(frame);
    if (!id) {
        return nullptr;
    }

    auto it = _messages.find(*id);
    if (it == _messages.end() || it->second.prototype == nullptr) {
        // Warn once per ID instead of on every frame, since unknown IDs usually show up at bus rate
        if (_warned_ids.insert(*id).second) {
            spdlog::warn("Skipping CAN ID 0x{:X}, it's not in the DBC or has no protobuf message", *id);
        }
        return nullptr;
    }

    const MessageMapping_s &mapping = it->second;
    std::shared_ptr<google::protobuf::Message> proto_message(mapping.prototype->New());

    for (const SignalMapping_s &sig : mapping.signals) {
        // Multiplexed signals are only in the frame when the mux signal matches their switch value
        if (sig.signal->MultiplexerIndicator() == dbcppp::ISignal::EMultiplexer::MuxValue &&
            (mapping.mux_signal == nullptr || mapping.mux_signal->Decode(frame.data) != sig.signal->MultiplexerSwitchValue())) {
            continue;
        }

        double value = sig.signal->RawToPhys(sig.signal->Decode(frame.data));
        set_field(*proto_message, sig.field, value);
    }

    return proto_message;
}

int comms::CANCodec::encode(const google::protobuf::Message &message, can_frame *frame) const {
    std::string type_name = message.GetTypeName();
    std::string message_name = string_to_lowercase(type_name.substr(type_name.find_last_of('.') + 1));

    auto id = _names_to_can_id.find(message_name);
    if (id == _names_to_can_id.end()) {
        spdlog::error("Could not find {} in the DBC, make sure the message is in the DBC file", type_name);
        return -EINVAL;
    }

    const MessageMapping_s &mapping = _messages.at(id->second);
    frame->can_id = id->second;
    frame->len = mapping.dbc_message->MessageSize();

    for (const SignalMapping_s &sig : mapping.signals) {
        double value = get_field(message, sig.field);
        sig.signal->Encode(sig.signal->PhysToRaw(value), frame->data);
    }

    return 0;
}

/****************************************************************
 * PRIVATE CLASS METHOD IMPLEMENTATIONS
 ****************************************************************/
comms::CANCodec::CANCodec(std::unique_ptr<dbcppp::INetwork> net) : _net(std::move(net)) {
    const google::protobuf::DescriptorPool *pool = google::protobuf::DescriptorPool::generated_pool();
    google::protobuf::MessageFactory *factory = google::protobuf::MessageFactory::generated_factory();

    for (const dbcppp::IMessage &msg : _net->Messages()) {
        MessageMapping_s mapping{&msg, nullptr, msg.MuxSignal(), {}};

        const google::protobuf::Descriptor *desc = pool->FindMessageTypeByName("hytech." + string_to_lowercase(msg.Name()));
        if (desc == nullptr) {
            spdlog::warn("No protobuf message for DBC message {}, it will be skipped", msg.Name());
        } else {
            mapping.prototype = factory->GetPrototype(desc);

            // Checked once here so a signal with no matching field can't crash encode or decode later
            for (const dbcppp::ISignal &sig : msg.Signals()) {
                const google::protobuf::FieldDescriptor *field = desc->FindFieldByName(sig.Name());
                if (field == nullptr) {
                    spdlog::warn("DBC signal {}.{} has no protobuf field, it will be skipped", msg.Name(), sig.Name());
                    continue;
                }
                if (!is_supported_field(field)) {
                    spdlog::warn("Protobuf field {} can't hold a CAN signal, it will be skipped", field->full_name());
                    continue;
                }
                mapping.signals.push_back({&sig, field});
            }
        }

        _messages.emplace(msg.Id(), std::move(mapping));
        _names_to_can_id.emplace(string_to_lowercase(msg.Name()), msg.Id());
    }
}

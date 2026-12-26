#define MCAP_IMPLEMENTATION
#include <atomic>
#include <mutex>
#include <fstream>
#include <random>

#include <MCAPLogger.hpp>
#include "version.h"

#if JETSON_ENABLED
#define RECORDINGS_DIR "/mnt/ssd/recordings"
#else
#define RECORDINGS_DIR "/home/nixos/recordings"
#endif

/****************************************************************
 * HELPER METHODS
 ****************************************************************/
static int get_next_log_number(const std::string& dir_path) {
  int max_file_number = 0;
  std::string largest_file_name; 

  try {
    for (const auto& entry : std::filesystem::directory_iterator(dir_path)) {
      if (entry.is_regular_file()) {
        std::string filename = entry.path().filename().string();
        try {
          int current_number = std::stoi(filename);
          if (current_number > max_file_number) {
              max_file_number = current_number;
          }
        } catch (const std::invalid_argument& e) {
          spdlog::error("Skipping non-numeric file: {}", filename);
        } 
      }
    }
  }  catch (const std::filesystem::filesystem_error& e) {
    spdlog::error("Filesystem error");
    return 0;
  } 

  // N.mcap and N_autonomy.mcap both parse as N, so the next run gets a new number
  return max_file_number + 1;
}

/* Random 128 bit hex ID shared by the general and autonomy logs from one run */
static std::string generate_session_id() {
    std::random_device rd;
    std::mt19937_64 gen((static_cast<uint64_t>(rd()) << 32) ^ rd());
    char buf[33];
    std::snprintf(buf, sizeof(buf), "%016llx%016llx",
                  static_cast<unsigned long long>(gen()), static_cast<unsigned long long>(gen()));
    return std::string(buf);
}

static std::vector<const google::protobuf::FileDescriptor *> get_pb_descriptors(const std::vector<std::string> &filenames) {
    std::vector<const google::protobuf::FileDescriptor *> descriptors;

    for (const auto &name : filenames) {
        const google::protobuf::FileDescriptor *file_descriptor = google::protobuf::DescriptorPool::generated_pool()->FindFileByName(name);

        if (!file_descriptor) {
            spdlog::error("File descriptor not found: {}", name);
        }
        else {
            descriptors.push_back(file_descriptor);
        }
    }
    return descriptors;
}

static std::string serialize_fd_set(const google::protobuf::Descriptor *toplevelDescriptor) {
    google::protobuf::FileDescriptorSet fdSet;
    std::queue<const google::protobuf::FileDescriptor *> toAdd;
    toAdd.push(toplevelDescriptor->file());
    std::unordered_set<std::string> seenDependencies;
    while (!toAdd.empty())
    {
        const google::protobuf::FileDescriptor *next = toAdd.front();
        toAdd.pop();
        next->CopyTo(fdSet.add_file());
        for (int i = 0; i < next->dependency_count(); ++i)
        {
            const auto &dep = next->dependency(i);
            if (seenDependencies.find(dep->name()) == seenDependencies.end())
            {
                seenDependencies.insert(dep->name());
                toAdd.push(dep);
            }
        }
    }
    return fdSet.SerializeAsString();
}

std::tuple<std::string, bool> core::MCAPLogger::status() {
    {
        std::lock_guard lock(_input_buffer_mutex);
    return std::make_tuple(_log_name, _logging);
}
}

static nlohmann::json git_metadata() {
    return {
        {"git_hash", Version::GIT_HASH},
        {"git_branch", Version::GIT_BRANCH},
        {"git_date", Version::GIT_DATE},
        {"has_uncommitted_changes", Version::HAS_UNCOMMITTED_CHANGES},
    };
}

static nlohmann::json generate_json_schema(const nlohmann::json& obj) {
    nlohmann::json schema;
    
    if (obj.is_object()) {
        schema["type"] = "object";
        schema["properties"] = nlohmann::json::object();
        for (auto& [key, value] : obj.items()) {
            schema["properties"][key] = generate_json_schema(value);
        }
    } else if (obj.is_array()) {
        schema["type"] = "array";
        if (!obj.empty()) {
            schema["items"] = generate_json_schema(obj[0]);
        }
    } else if (obj.is_boolean()) {
        schema["type"] = "boolean";
    } else if (obj.is_number_integer()) {
        schema["type"] = "integer";
    } else if (obj.is_number_float()) {
        schema["type"] = "number";
    } else if (obj.is_string()) {
        schema["type"] = "string";
    } else if (obj.is_null()) {
        schema["type"] = "null";
    }
    
    return schema;
}
 
/****************************************************************
 * PUBLIC CLASS METHOD IMPLEMENTATIONS
 ****************************************************************/
void core::MCAPLogger::create(const std::string &base_dir, const mcap::McapWriterOptions &options, const std::string &params_file) {
    MCAPLogger* expected = nullptr;
    MCAPLogger* local = new MCAPLogger(base_dir, options, params_file);
    if(!_s_instance.compare_exchange_strong(expected, local, std::memory_order_release, std::memory_order_relaxed)) {
        // Already initialized, delete local instance
        delete local;
    }
}

core::MCAPLogger& core::MCAPLogger::instance() {
    MCAPLogger* instance = _s_instance.load(std::memory_order_acquire);
    assert(instance != nullptr && "MCAPLogger has not been initialized");
    return *instance;
}

void core::MCAPLogger::destroy() {
    MCAPLogger* instance = _s_instance.exchange(nullptr, std::memory_order_acq_rel);
    if (instance) {
        delete instance;
    }
}

int core::MCAPLogger::open_new_mcap() {
#if HOOTL_ENABLED
    /* Sim runs log next to the checkout, in the dir the app passes in */
    const std::string dir = _base_dir;
#else
    const std::string dir = std::string(RECORDINGS_DIR) + "/";
#endif
    const std::string log_number = std::to_string(get_next_log_number(dir));
    _session_id = generate_session_id();
    _log_name = dir + log_number + ".mcap";
    spdlog::info("Starting log session {}", _session_id);

    if (_open_log_file(_file(LogStream::General), _log_name, "general") != 0) {
        return -1;
    }
    if (_open_log_file(_file(LogStream::Autonomy), dir + log_number + "_autonomy.mcap", "autonomy") != 0) {
        _file(LogStream::General).writer.close();
        return -1;
    }

    log_params(_initial_params);
    _log_git_metadata();

    spdlog::info("Successfully added params and git metadata");

    return 0;
}

int core::MCAPLogger::_open_log_file(LogFile_s &file, const std::string &name, const std::string &stream_name) {
    file.name = name;
    file.name_to_id_map.clear();
    file.type_to_schema_id_map.clear();
    spdlog::info("Attempting to open new MCAP file: {}", name);

    const auto res = file.writer.open(name, _options);
    if (!res.ok()) {
        spdlog::error("Failed to open {} for writing: {}", name, res.message);
        return -1;
    }

    // Written right after the header so it's still there if the car turns off and the file gets cut off
    mcap::Metadata session;
    session.name = "session";
    session.metadata = {{"session_id", _session_id}, {"stream", stream_name}};
    const auto meta_res = file.writer.write(session);
    if (!meta_res.ok()) {
        spdlog::error("Failed to write session metadata to {}: {}", name, meta_res.message);
    }

    std::vector<std::string> proto_names = {"hytech_msgs.proto", "ht_can.proto", "dv_msgs.proto",
                                            "foxglove/PointCloud.proto", "foxglove/SceneUpdate.proto", "foxglove/FrameTransform.proto",
                                            "foxglove/CompressedVideo.proto", "foxglove/CompressedImage.proto", "foxglove/RawImage.proto", "foxglove/ImageAnnotations.proto"};

    auto descriptors = get_pb_descriptors(proto_names);

    for (const auto &file_descriptor : descriptors) {
        for (int i = 0; i < file_descriptor->message_type_count(); i++) {
            const google::protobuf::Descriptor *message_descriptor = file_descriptor->message_type(i);
            mcap::Schema schema(message_descriptor->full_name(), "protobuf", serialize_fd_set(message_descriptor));
            file.writer.addSchema(schema);
            mcap::Channel channel(message_descriptor->name(), "protobuf", schema.id);
            file.writer.addChannel(channel);
            file.name_to_id_map[message_descriptor->name()] = channel.id;
            file.type_to_schema_id_map[message_descriptor->name()] = schema.id;
        }
    }

    spdlog::info("Successfully added message descriptions to {}", name);

    mcap::Schema config_schema("drivebrain_configuration", "jsonschema", _params_schema_json.dump());
    file.writer.addSchema(config_schema);
    mcap::Channel config_channel("drivebrain_configuration", "json", config_schema.id);
    file.writer.addChannel(config_channel);
    file.name_to_id_map["drivebrain_configuration"] = config_channel.id;
    file.type_to_schema_id_map["drivebrain_configuration"] = config_schema.id;

    const nlohmann::json git_metadata_json = git_metadata();
    mcap::Schema git_schema("GitMetadata", "jsonschema", generate_json_schema(git_metadata_json).dump());
    file.writer.addSchema(git_schema);
    mcap::Channel git_channel("GitMetadata", "json", git_schema.id);
    file.writer.addChannel(git_channel);
    file.name_to_id_map["GitMetadata"] = git_channel.id;
    file.type_to_schema_id_map["GitMetadata"] = git_schema.id;

    return 0;
}

int core::MCAPLogger::close_active_mcap() {
    for (auto &file : _files) {
        file.writer.close();
    }
    return 0;
}

void core::MCAPLogger::init_logging() {
    {
        std::lock_guard lock(_input_buffer_mutex);
        _logging = true;
    }
    _msg_log_thread = std::thread([this]() { _handle_log_to_file(); });
    spdlog::info("Msg log thread spawned");
}

int core::MCAPLogger::log_msg(core::MsgType message, const std::string &topic, core::LogStream stream) {
    mcap::Timestamp log_time = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    RawMessage_s new_message; 
    new_message.log_time = log_time;
    new_message.serialized_data = message->SerializeAsString(); 
    new_message.type_name = message->GetDescriptor()->name();
    new_message.message_name = topic.empty() ? new_message.type_name : topic;
    new_message.stream = stream;
    {
        std::unique_lock lock(_input_buffer_mutex);
        if (!_logging) return -1; // Logging is not active, return an error code
        _input_buffer.push_back(std::move(new_message)); 
        _input_buffer_cv.notify_one(); 
   }

    return 0;
}

/****************************************************************
 * PRIVATE CLASS METHOD IMPLEMENTATIONS
 ****************************************************************/
core::MCAPLogger::MCAPLogger(const std::string &base_dir, const mcap::McapWriterOptions &options, const std::string &params_file) : _options(options), _base_dir(base_dir) {
    std::fstream raw_param_file(params_file);
    nlohmann::json params_config = nlohmann::json::parse(raw_param_file);
    _initial_params = params_config; // Used in open_new_mcap to log initial params
    _params_schema_json = generate_json_schema(params_config);
}

void core::MCAPLogger::_handle_log_to_file() {
    static std::deque<RawMessage_s> write_buffer; // The buffer to be copied over to
    
    while (true) {
        {
            std::unique_lock lock(_input_buffer_mutex);
            _input_buffer_cv.wait(lock, [this](){ return !_input_buffer.empty() || !_logging;});
            if (!_logging && _input_buffer.empty()) {
                break;
            }

            write_buffer = std::move(_input_buffer);
        }

        for (auto &msg : write_buffer) {
            mcap::Message msg_to_log;
            msg_to_log.data = reinterpret_cast<const std::byte *>(msg.serialized_data.data());
            msg_to_log.dataSize = msg.serialized_data.size();

            msg_to_log.logTime = msg.log_time;
            msg_to_log.publishTime = msg.log_time;

            LogFile_s &file = _file(msg.stream);
            auto channel = file.name_to_id_map.find(msg.message_name);
            if (channel == file.name_to_id_map.end()) {
                // first message on this topic, add a channel for it with its message type's schema
                mcap::Channel new_channel(msg.message_name, "protobuf", file.type_to_schema_id_map[msg.type_name]);
                file.writer.addChannel(new_channel);
                channel = file.name_to_id_map.emplace(msg.message_name, new_channel.id).first;
            }
            msg_to_log.channelId = channel->second;
            auto write_res = file.writer.write(msg_to_log);
        }
        write_buffer.clear();
    }
}   

int core::MCAPLogger::log_params(nlohmann::json params) {
    mcap::Timestamp log_time = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();

    RawMessage_s msg;
    msg.log_time = log_time;
    msg.serialized_data = params.dump();
    msg.message_name = "drivebrain_configuration";

    // Params go in both files so each one makes sense on its own
    RawMessage_s autonomy_msg = msg;
    autonomy_msg.stream = LogStream::Autonomy;
    {
        std::unique_lock lock(_input_buffer_mutex);
        _input_buffer.push_back(std::move(msg));
        _input_buffer.push_back(std::move(autonomy_msg));
        _input_buffer_cv.notify_one();
    }

    return 0;
}

int core::MCAPLogger::_log_git_metadata() {
    mcap::Timestamp log_time = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();

    RawMessage_s msg;
    msg.log_time = log_time;
    msg.serialized_data = git_metadata().dump();
    msg.type_name = "GitMetadata";
    msg.message_name = "GitMetadata";

    RawMessage_s autonomy_msg = msg;
    autonomy_msg.stream = LogStream::Autonomy;
    {
        std::unique_lock lock(_input_buffer_mutex);
        _input_buffer.push_back(std::move(msg));
        _input_buffer.push_back(std::move(autonomy_msg));
        _input_buffer_cv.notify_one();
    }

    return 0;
}


#pragma once 

#include <deque> 
#include <thread> 
#include <mutex> 
#include <condition_variable>
#include <atomic>
#include <cassert>
#include <queue> 
#include <chrono>
#include <array>
#include <mcap/writer.hpp>
#include <google/protobuf/descriptor.pb.h>
#include <foxglove/websocket/base64.hpp>
#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>

namespace core {

    /**
     * Which log file a message goes to. Autonomy data (lidar, cameras, perception, slam) is
     * logged to its own file so the general log stays small. Both files from the same run share
     * a session ID so DOPs can group them back together.
     */
    enum class LogStream { General = 0, Autonomy = 1 };

    struct RawMessage_s {
        std::string serialized_data;
        std::string message_name; // topic
        std::string type_name;
        mcap::Timestamp log_time;
        LogStream stream = LogStream::General;
    };

    using MsgType = std::shared_ptr<const google::protobuf::Message>;

    class MCAPLogger {
        public: 

            /**
             * Constructor for initializing a new MCAPLogger singleton instance 
             * 
             * @param base_dir the directory in which the log file should be created
             * @param options options to create the mcap with 
             */
            static void create(const std::string &base_dir, const mcap::McapWriterOptions &options, const std::string &params_file);

            /**
             * Fetches MCAPLogger singleton instance
             *
             * @retun MCAPLogger instance
             */
            static MCAPLogger& instance();

            /**
             * Destroys the MCAPLogger singleton instance, stopping logging and freeing resources
             */
            static void destroy();
            
            /**
             * Destructs MCAPLogger instance, frees singleton instance and joins all running log threads
             */
            ~MCAPLogger() {
              spdlog::info("Destructing mcap logger");
              {
                std::lock_guard lock(_input_buffer_mutex);
                _logging = false;
              }

              _param_cv.notify_all();
              _input_buffer_cv.notify_all();
              if(_param_log_thread.joinable()) _param_log_thread.join();
              if(_msg_log_thread.joinable()) _msg_log_thread.join();

              close_active_mcap();
              _s_instance.store(nullptr, std::memory_order_release);
              spdlog::info("Msg logger singleton instance released");
            }
            
            /**
             * Opens a new general and autonomy mcap file (N.mcap and N_autonomy.mcap) with a shared
             * session ID, and adds options and all protobuf schema to both
             * 
             * @return 0 on success, negative err code on failure
             */
            int open_new_mcap();

            /**
             * Closes the current mcap files. Only runs if there are files open. 
             * @return 0 on success, negative err code on failure
             */
            int close_active_mcap();

            /**
             * Adds params schema to allow for parameter logging
             * @return 0 on success, negative err code on failure
             */
            int add_params_schema();

            /**
             * Fetches the current logger status
             * @return A tuple containing the name of the general file being logged to, and whether or not the logging process is active
            */
            std::tuple<std::string, bool> status();

            /**
             * Kicks off the message logging & param logging thread and begins writing to a log file.
            */
            void init_logging();

            /**
             * Logs a protobuf message to the current MCAP file for its stream
             * 
             * @param message the message to be logged
             * @param topic topic to log on, defaults to the message type name. A new topic gets its channel on first use.
             * @param stream which log file the message goes to, defaults to the general log
             * @return 0 on success, negative err code on failure
             */
            int log_msg(MsgType message, const std::string &topic = "", LogStream stream = LogStream::General); 

            /**
             * Logs the json params to both current MCAP files
             *
             * @param The parameters to be logged, in JSON format
             * @return 0 on success, negative err code on failure
             */
            int log_params(nlohmann::json params);

        private:
          
            /* Private constructor to be called by init method */
            MCAPLogger(const std::string &base_dir, const mcap::McapWriterOptions &options, const std::string &params_file);

            /**
             * Spawned by thread, loops until end of program life or error occurs. 
             * Logs all queued messages to a file. 
             */
            void _handle_log_to_file();  
            
            /**
             * Logs the git metadata of the running build to the GitMetadata topic in both files
             *
             * @return 0 on success, negative err code on failure
             */
            int _log_git_metadata();

            /* One open mcap file and the channels/schemas added to it */
            struct LogFile_s {
                mcap::McapWriter writer;
                std::string name;
                std::unordered_map<std::string, uint32_t> name_to_id_map;
                std::unordered_map<std::string, uint16_t> type_to_schema_id_map;
            };

            /**
             * Opens one mcap file, writes its session metadata record, and adds all the schemas to it
             *
             * @return 0 on success, negative err code on failure
             */
            int _open_log_file(LogFile_s &file, const std::string &name, const std::string &stream_name);

            LogFile_s &_file(LogStream stream) { return _files[static_cast<size_t>(stream)]; }

            /* Singleton move semantics */
            MCAPLogger(const MCAPLogger&) = delete;
            MCAPLogger& operator=(const MCAPLogger&) = delete;

            /* Singleton instance */
            inline static std::atomic<MCAPLogger*> _s_instance;
        
            /* Message log management */
            std::deque<RawMessage_s> _input_buffer; 
            std::mutex _input_buffer_mutex;
            std::condition_variable _input_buffer_cv; 
            std::thread _msg_log_thread;
  
            /* Param log management */
            std::mutex _param_mutex;
            std::condition_variable _param_cv;
            std::thread _param_log_thread;

            /* MCAP utilities */
            std::array<LogFile_s, 2> _files; // indexed by LogStream
            mcap::McapWriterOptions _options;
            
            /* State */
            nlohmann::json _params_schema_json;
            nlohmann::json _initial_params;
            std::string _session_id;
            std::string _base_dir;
            std::string _log_name = "NONE";
            bool _logging = false;
    };

}

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <iostream>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "hm3d/drone_link.hpp"
#include "hm3d/pilot.hpp"

// Standalone Milestone 2 Autonomous Pilot Binary (100% blind to house_spec.json).
// Connects to a drone (or hm3d_sim --serve-port) over TCP/Wi-Fi, consumes ONLY live
// telemetry + video frames, sends flight commands, and records sensor_stream/ locally.

int main(int argc, char** argv) {
    std::string host = "127.0.0.1";
    int port = 0;
    std::string out_dir;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--connect" && i + 1 < argc) {
            const std::string hp = argv[++i];
            const size_t colon = hp.find(':');
            if (colon == std::string::npos) {
                std::cerr << "Invalid --connect (expected host:port)\n";
                return 1;
            }
            host = hp.substr(0, colon);
            port = std::stoi(hp.substr(colon + 1));
        } else if (arg == "--out" && i + 1 < argc) {
            out_dir = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "Usage: hm3d_pilot --connect <host:port> --out <pilot_capture_dir>\n";
            return 0;
        } else {
            std::cerr << "Unknown argument: " << arg << "\n";
            return 1;
        }
    }

    if (port <= 0 || out_dir.empty()) {
        std::cerr << "Usage: hm3d_pilot --connect <host:port> --out <pilot_capture_dir>\n";
        return 1;
    }

    int fd = -1;
    for (int attempt = 0; attempt < 30; ++attempt) {
        fd = ::socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0) return 5;
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = ::htons(static_cast<uint16_t>(port));
        ::inet_pton(AF_INET, host.c_str(), &addr.sin_addr);
        if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0) {
            break;
        }
        ::close(fd);
        fd = -1;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (fd < 0) {
        std::cerr << "Error: could not connect to drone at " << host << ":" << port << "\n";
        return 5;
    }

    uint8_t tag = 0;
    std::vector<uint8_t> payload;
    if (!hm3d::tcp_recv_frame(fd, tag, payload) || tag != 'C') {
        std::cerr << "Error: expected calibration frame 'C'\n";
        ::close(fd);
        return 5;
    }
    const std::string cal_json(reinterpret_cast<const char*>(payload.data()), payload.size());
    const hm3d::PilotCalibration cal = hm3d::parse_pilot_calibration_json(cal_json, 0.25);

    hm3d::AutonomousPilot pilot(cal);
    pilot.enable_bundle_recording(out_dir);

    std::optional<hm3d::SensorPacket> pending_sensor;
    std::optional<hm3d::VideoFramePacket> pending_video;

    while (hm3d::tcp_recv_frame(fd, tag, payload)) {
        if (tag == 'E') {
            if (pending_sensor.has_value()) {
                pilot.on_telemetry(*pending_sensor, pending_video);
            }
            break;
        }
        if (tag == 'S') {
            const std::string s_json(reinterpret_cast<const char*>(payload.data()), payload.size());
            pending_sensor = hm3d::parse_sensor_packet_json(s_json);
            pending_video.reset();

            // Peek whether a video frame 'V' immediately follows when we requested RGB?
            // Protocol: server sends 'S', optionally followed by 'V' if previous command set capture_rgb,
            // then blocks for 'K'. To keep framing unambiguous, check if previous command requested RGB.
            static bool expect_video_next = false;
            if (expect_video_next) {
                uint8_t vtag = 0;
                std::vector<uint8_t> vpay;
                if (hm3d::tcp_recv_frame(fd, vtag, vpay) && vtag == 'V' && vpay.size() >= 16) {
                    hm3d::VideoFramePacket vp;
                    uint32_t w = 0, h = 0;
                    uint64_t sq = 0;
                    std::memcpy(&w, vpay.data() + 0, 4);
                    std::memcpy(&h, vpay.data() + 4, 4);
                    std::memcpy(&sq, vpay.data() + 8, 8);
                    vp.width = static_cast<int>(w);
                    vp.height = static_cast<int>(h);
                    vp.seq = sq;
                    vp.timestamp_s = pending_sensor->timestamp_s;
                    vp.camera_id = cal.camera.id;
                    vp.rgb.assign(vpay.begin() + 16, vpay.end());
                    pending_video = std::move(vp);
                }
            }

            const hm3d::ControlSetpoint cmd = pilot.on_telemetry(*pending_sensor, pending_video);
            expect_video_next = cmd.capture_rgb;

            if (pilot.is_mission_complete()) {
                hm3d::tcp_send_frame(fd, 'E', nullptr, 0);
                break;
            }
            const std::string k_json = hm3d::serialize_control_setpoint_json(cmd);
            if (!hm3d::tcp_send_frame(fd, 'K', k_json.data(), static_cast<uint32_t>(k_json.size()))) {
                break;
            }
        }
    }

    ::close(fd);
    pilot.finalize_recording();
    return 0;
}

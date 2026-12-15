#include "hm3d/drone_link.hpp"

#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <iomanip>
#include <sstream>

#include "hm3d/json.hpp"

namespace hm3d {

std::string serialize_sensor_packet_json(const SensorPacket& pkt) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(6);
    ss << "{\"seq\": " << pkt.seq
       << ", \"timestamp_s\": " << pkt.timestamp_s
       << ", \"flight_state\": " << static_cast<int>(pkt.flight_state)
       << ", \"safety_shield_triggered\": " << (pkt.safety_shield_triggered ? "true" : "false")
       << ", \"accel_body_mps2\": [" << pkt.accel_body_mps2[0] << ", " << pkt.accel_body_mps2[1] << ", " << pkt.accel_body_mps2[2] << "]"
       << ", \"gyro_body_rps\": [" << pkt.gyro_body_rps[0] << ", " << pkt.gyro_body_rps[1] << ", " << pkt.gyro_body_rps[2] << "]"
       << ", \"attitude_rpy_rad\": [" << pkt.attitude_rpy_rad[0] << ", " << pkt.attitude_rpy_rad[1] << ", " << pkt.attitude_rpy_rad[2] << "]"
       << ", \"est_vel_body_mps\": [" << pkt.est_vel_body_mps[0] << ", " << pkt.est_vel_body_mps[1] << ", " << pkt.est_vel_body_mps[2] << "]"
       << ", \"ir_scans\": [";
    for (size_t i = 0; i < pkt.ir_scans.size(); ++i) {
        const auto& s = pkt.ir_scans[i];
        if (i > 0) ss << ", ";
        ss << "{\"sensor_id\": \"" << s.sensor_id << "\", \"ranges_m\": [";
        for (size_t r = 0; r < s.ranges_m.size(); ++r) {
            if (r > 0) ss << ", ";
            ss << s.ranges_m[r];
        }
        ss << "], \"status\": [";
        for (size_t r = 0; r < s.status.size(); ++r) {
            if (r > 0) ss << ", ";
            ss << s.status[r];
        }
        ss << "]}";
    }
    ss << "]}";
    return ss.str();
}

SensorPacket parse_sensor_packet_json(const std::string& json_text) {
    const JsonValue j = parse_json(json_text);
    SensorPacket pkt;
    pkt.seq = static_cast<uint64_t>(j.at("seq").as_number());
    pkt.timestamp_s = j.at("timestamp_s").as_number();
    pkt.flight_state = static_cast<FlightState>(j.at("flight_state").as_int());
    pkt.safety_shield_triggered = j.at("safety_shield_triggered").as_bool();

    auto read3 = [&](const std::string& key) {
        const auto& a = j.at(key).as_array();
        return std::array<double, 3>{a[0].as_number(), a[1].as_number(), a[2].as_number()};
    };
    pkt.accel_body_mps2 = read3("accel_body_mps2");
    pkt.gyro_body_rps = read3("gyro_body_rps");
    pkt.attitude_rpy_rad = read3("attitude_rpy_rad");
    pkt.est_vel_body_mps = read3("est_vel_body_mps");

    for (const auto& sj : j.at("ir_scans").as_array()) {
        IrScanPacket scan;
        scan.sensor_id = sj.at("sensor_id").as_string();
        for (const auto& v : sj.at("ranges_m").as_array()) {
            scan.ranges_m.push_back(v.as_number());
        }
        for (const auto& v : sj.at("status").as_array()) {
            scan.status.push_back(v.as_int());
        }
        pkt.ir_scans.push_back(std::move(scan));
    }
    return pkt;
}

std::string serialize_control_setpoint_json(const ControlSetpoint& cmd) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(6);
    ss << "{\"heartbeat_seq\": " << cmd.heartbeat_seq
       << ", \"ack_sensor_seq\": " << cmd.ack_sensor_seq
       << ", \"mode_cmd\": " << static_cast<int>(cmd.mode_cmd)
       << ", \"vx_body_mps\": " << cmd.vx_body_mps
       << ", \"vy_body_mps\": " << cmd.vy_body_mps
       << ", \"vz_world_mps\": " << cmd.vz_world_mps
       << ", \"yaw_rate_rps\": " << cmd.yaw_rate_rps
       << ", \"capture_rgb\": " << (cmd.capture_rgb ? "true" : "false")
       << "}";
    return ss.str();
}

ControlSetpoint parse_control_setpoint_json(const std::string& json_text) {
    const JsonValue j = parse_json(json_text);
    ControlSetpoint cmd;
    cmd.heartbeat_seq = static_cast<uint64_t>(j.at("heartbeat_seq").as_number());
    cmd.ack_sensor_seq = static_cast<uint64_t>(j.at("ack_sensor_seq").as_number());
    cmd.mode_cmd = static_cast<ModeCmd>(j.at("mode_cmd").as_int());
    cmd.vx_body_mps = j.at("vx_body_mps").as_number();
    cmd.vy_body_mps = j.at("vy_body_mps").as_number();
    cmd.vz_world_mps = j.at("vz_world_mps").as_number();
    cmd.yaw_rate_rps = j.at("yaw_rate_rps").as_number();
    cmd.capture_rgb = j.at("capture_rgb").as_bool();
    return cmd;
}

namespace {

bool send_all(int fd, const uint8_t* data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        const ssize_t n = ::send(fd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0) return false;
        sent += static_cast<size_t>(n);
    }
    return true;
}

bool recv_all(int fd, uint8_t* data, size_t len) {
    size_t got = 0;
    while (got < len) {
        const ssize_t n = ::recv(fd, data + got, len - got, 0);
        if (n <= 0) return false;
        got += static_cast<size_t>(n);
    }
    return true;
}

}  // namespace

bool tcp_send_frame(int fd, uint8_t tag, const void* payload, uint32_t len) {
    uint8_t header[5];
    header[0] = tag;
    header[1] = static_cast<uint8_t>(len & 0xFF);
    header[2] = static_cast<uint8_t>((len >> 8) & 0xFF);
    header[3] = static_cast<uint8_t>((len >> 16) & 0xFF);
    header[4] = static_cast<uint8_t>((len >> 24) & 0xFF);
    if (!send_all(fd, header, 5)) return false;
    if (len > 0 && !send_all(fd, reinterpret_cast<const uint8_t*>(payload), len)) return false;
    return true;
}

bool tcp_recv_frame(int fd, uint8_t& tag, std::vector<uint8_t>& payload) {
    uint8_t header[5];
    if (!recv_all(fd, header, 5)) return false;
    tag = header[0];
    const uint32_t len = static_cast<uint32_t>(header[1]) |
                         (static_cast<uint32_t>(header[2]) << 8) |
                         (static_cast<uint32_t>(header[3]) << 16) |
                         (static_cast<uint32_t>(header[4]) << 24);
    payload.resize(len);
    if (len > 0 && !recv_all(fd, payload.data(), len)) return false;
    return true;
}

}  // namespace hm3d

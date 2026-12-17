// SPDX-License-Identifier: GPL-3.0
// Copyright (C) 2026 wentywenty

/**
 * @file protocol.cpp
 * @brief TWS BMS Modbus protocol implementation over serial UART.
 * @details Implements the BmsProtocol class for communicating with the TWS BMS
 *          via Modbus RTU over a serial port. Handles register read/write,
 *          CRC16 calculation, and parsing of battery status frames.
 */
 
#include "bms_driver.hpp"
#include "protocol/serial/serial_port.hpp"
#include <fcntl.h>
#include <unistd.h>
#include <cstring>
#include <iostream>
#include <poll.h>
#include <iomanip>

namespace tws_bms {

#define FUNC_READ 0x03
#define FUNC_WRITE_SINGLE 0x06
#define FUNC_WRITE_MULTI 0x10
#define REG_IO_CONTROL 0x9014
#define REG_VERSION_SW 0x9026
#define REG_VERSION_HW 0x9027
#define REG_SOH 0x9029
#define REG_CYCLES 0x902C

static const uint8_t aucCRCHi[] = {
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40,
    0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40, 0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41,
    0x00, 0xC1, 0x81, 0x40, 0x01, 0xC0, 0x80, 0x41, 0x01, 0xC0, 0x80, 0x41, 0x00, 0xC1, 0x81, 0x40
};

static const uint8_t aucCRCLo[] = {
    0x00, 0xC0, 0xC1, 0x01, 0xC3, 0x03, 0x02, 0xC2, 0xC6, 0x06, 0x07, 0xC7, 0x05, 0xC5, 0xC4, 0x04,
    0xCC, 0x0C, 0x0D, 0xCD, 0x0F, 0xCF, 0xCE, 0x0E, 0x0A, 0xCA, 0xCB, 0x0B, 0xC9, 0x09, 0x08, 0xC8,
    0xD8, 0x18, 0x19, 0xD9, 0x1B, 0xDB, 0xDA, 0x1A, 0x1E, 0xDE, 0xDF, 0x1F, 0xDD, 0x1D, 0x1C, 0xDC,
    0x14, 0xD4, 0xD5, 0x15, 0xD7, 0x17, 0x16, 0xD6, 0xD2, 0x12, 0x13, 0xD3, 0x11, 0xD1, 0xD0, 0x10,
    0xF0, 0x30, 0x31, 0xF1, 0x33, 0xF3, 0xF2, 0x32, 0x36, 0xF6, 0xF7, 0x37, 0xF5, 0x35, 0x34, 0xF4,
    0x3C, 0xFC, 0xFD, 0x3D, 0xFF, 0x3F, 0x3E, 0xFE, 0xFA, 0x3A, 0x3B, 0xFB, 0x39, 0xF9, 0xF8, 0x38,
    0x28, 0xE8, 0xE9, 0x29, 0xEB, 0x2B, 0x2A, 0xEA, 0xEE, 0x2E, 0x2F, 0xEF, 0x2D, 0xED, 0xEC, 0x2C,
    0xE4, 0x24, 0x25, 0xE5, 0x27, 0xE7, 0xE6, 0x26, 0x22, 0xE2, 0xE3, 0x23, 0xE1, 0x21, 0x20, 0xE0,
    0xA0, 0x60, 0x61, 0xA1, 0x63, 0xA3, 0xA2, 0x62, 0x66, 0xA6, 0xA7, 0x67, 0xA5, 0x65, 0x64, 0xA4,
    0x6C, 0xAC, 0xAD, 0x6D, 0xAF, 0x6F, 0x6E, 0xAE, 0xAA, 0x6A, 0x6B, 0xAB, 0x69, 0xA9, 0xA8, 0x68,
    0x78, 0xB8, 0xB9, 0x79, 0xBB, 0x7B, 0x7A, 0xBA, 0xBE, 0x7E, 0x7F, 0xBF, 0x7D, 0xBD, 0xBC, 0x7C,
    0xB4, 0x74, 0x75, 0xB5, 0x77, 0xB7, 0xB6, 0x76, 0x72, 0xB2, 0xB3, 0x73, 0xB1, 0x71, 0x70, 0xB0,
    0x50, 0x90, 0x91, 0x51, 0x93, 0x53, 0x52, 0x92, 0x96, 0x56, 0x57, 0x97, 0x55, 0x95, 0x94, 0x54,
    0x9C, 0x5C, 0x5D, 0x9D, 0x5F, 0x9F, 0x9E, 0x5E, 0x5A, 0x9A, 0x9B, 0x5B, 0x99, 0x59, 0x58, 0x98,
    0x88, 0x48, 0x49, 0x89, 0x4B, 0x8B, 0x8A, 0x4A, 0x4E, 0x8E, 0x8F, 0x4F, 0x8D, 0x4D, 0x4C, 0x8C,
    0x44, 0x84, 0x85, 0x45, 0x87, 0x47, 0x46, 0x86, 0x82, 0x42, 0x43, 0x83, 0x41, 0x81, 0x80, 0x40
};

BmsProtocol::BmsProtocol(const std::string& port_name, int baud_rate,
                          int timeout_ms, uint8_t dev_addr)
    : port_name_(port_name), baud_rate_(baud_rate),
      dev_addr_(dev_addr), timeout_ms_(timeout_ms) {}

BmsProtocol::~BmsProtocol() { close_port(); }

bool BmsProtocol::open() {
    return serial_.open(port_name_, baud_rate_);
}

void BmsProtocol::close_port() { serial_.close(); }
bool BmsProtocol::is_open() const { return serial_.is_open(); }

uint16_t BmsProtocol::calculate_crc(const uint8_t *data, size_t len) {
    uint8_t ucCRCHi = 0xFF, ucCRCLo = 0xFF;
    int iIndex;
    while(len--) {
        iIndex = ucCRCLo ^ *(data++);
        ucCRCLo = (uint8_t)(ucCRCHi ^ aucCRCHi[iIndex]);
        ucCRCHi = aucCRCLo[iIndex];
    }
    return (uint16_t)(ucCRCHi << 8 | ucCRCLo);
}

void BmsProtocol::send_read_request(uint16_t start_addr, uint16_t num_regs) {
    uint8_t frame[8] = {dev_addr_, FUNC_READ, (uint8_t)(start_addr >> 8), (uint8_t)start_addr, (uint8_t)(num_regs >> 8), (uint8_t)num_regs};
    uint16_t crc = calculate_crc(frame, 6);
    frame[6] = crc & 0xFF; frame[7] = crc >> 8;
    ssize_t _ = serial_.write_raw(frame, 8);
    (void)_;
}

bool BmsProtocol::read_response(std::vector<uint8_t>& buffer, int expected_bytes) {
    if (!serial_.is_open()) return false;
    buffer.assign(expected_bytes, 0);
    int total_read = 0;
    struct pollfd pfd = {serial_.fd(), POLLIN, 0};
    
    // Using dynamic timeout from constructor
    while (total_read < expected_bytes) {
        int ret = poll(&pfd, 1, timeout_ms_);
        if (ret > 0) {
            int n = serial_.read_teed(buffer.data() + total_read, expected_bytes - total_read);
            if (n > 0) {
                total_read += n;
            } else if (n < 0 && errno != EAGAIN) {
                break;
            } else {
                break; // Should not happen with poll
            }
        } else {
            break; // Timeout or error
        }
    }

    if (total_read < 5) return false;
    uint16_t received_crc = buffer[total_read-2] | (buffer[total_read-1] << 8);
    uint16_t calc_crc = calculate_crc(buffer.data(), total_read - 2);
    
    if (received_crc != calc_crc) {
        // Optional: std::cerr << "[CRC Error] Recv: " << received_crc << " Calc: " << calc_crc << std::endl;
        return false;
    }
    if (buffer[1] & 0x80) return false;
    return (total_read == expected_bytes);
}

bool BmsProtocol::read_basic_info(bms::BatteryStatus& status) {
    serial_.flush();
    send_read_request(0x9000, 15);
    std::vector<uint8_t> buf;
    if (read_response(buf, 35)) {
        status.work_state = get_u16(buf, 3);
        status.voltage = get_u32(buf, 7) / 1000.0;
        status.current = get_i32(buf, 11) / 1000.0;
        status.max_cell_voltage = get_u16(buf, 15) / 1000.0;
        status.min_cell_voltage = get_u16(buf, 17) / 1000.0;
        status.temperature = static_cast<float>(get_u16(buf, 19)) - 40.0f;
        status.protect_status = get_u32(buf, 27);
        return true;
    }
    return false;
}

bool BmsProtocol::read_version_info(bms::BatteryStatus& status) {
    serial_.flush();
    send_read_request(REG_VERSION_SW, 2);
    std::vector<uint8_t> resp;
    if (read_response(resp, 9)) {
        status.sw_version = get_u16(resp, 3);
        status.hw_version = get_u16(resp, 5);
        
        usleep(50000); serial_.flush();
        send_read_request(REG_SOH, 1);
        if (read_response(resp, 7)) status.soh = get_u16(resp, 3);
        
        usleep(50000); serial_.flush();
        send_read_request(REG_CYCLES, 2);
        if (read_response(resp, 9)) status.cycles = get_u32(resp, 3);
        
        return true;
    }
    return false;
}

bool BmsProtocol::read_capacity_info(bms::BatteryStatus& status) {
    serial_.flush();
    send_read_request(0x9028, 4); 
    std::vector<uint8_t> buf;
    if (read_response(buf, 13)) {
         status.percentage = get_u16(buf, 3) / 100.0;
         status.soh = get_u16(buf, 5);
         status.charge = get_u32(buf, 7) / 1000.0;
         status.capacity = status.charge / (status.percentage > 0.001 ? status.percentage : 1.0);
         return true;
    }
    return false;
}

bool BmsProtocol::read_io_state(bms::BatteryStatus& status) {
    usleep(50000);
    serial_.flush();
    send_read_request(REG_IO_CONTROL, 2);
    std::vector<uint8_t> buf;
    if (read_response(buf, 9)) {
        status.io_state = get_u32(buf, 3);
        status.power_on = (status.io_state & 0x0A) == 0x0A ? 1 : 0;
        return true;
    }
    return false;
}

bool BmsProtocol::read_serial_number(std::string& sn) {
    // The pack needs a bus quiet gap after the previous reply before answering
    // 0x9016. Sending immediately after read_io_state()/read_version_info()
    // makes it drop the SN request and time out every poll round.
    usleep(50000);
    serial_.flush();
    send_read_request(0x9016, 16);
    std::vector<uint8_t> buf;
    if (read_response(buf, 37)) {
        char sn_str[33]; for(int i=0; i<32; i++) sn_str[i] = buf[3+i]; sn_str[32] = '\0';
        sn = std::string(sn_str); return true;
    }
    return false;
}

// Vendor display version string at 0xB007, e.g. "v007 20260709-00" (8 regs =
// 16 ASCII chars, NUL/space padded). Distinct from the 0x9026 SW/HW words:
// those are internal version numbers, this is what the vendor tool shows.
bool BmsProtocol::read_app_version_string(std::string& out) {
    usleep(50000);
    serial_.flush();
    send_read_request(0xB007, 8);
    std::vector<uint8_t> buf;
    if (read_response(buf, 21)) {
        std::string s(reinterpret_cast<const char*>(buf.data() + 3), 16);
        while (!s.empty() && (s.back() == '\0' || s.back() == ' ')) s.pop_back();
        out = s;
        return true;
    }
    return false;
}

bool BmsProtocol::set_discharge_output(bool enable) {
    uint16_t val = enable ? 0x0003 : 0x0001;
    serial_.flush();
    uint8_t f6[8] = {dev_addr_, FUNC_WRITE_SINGLE, (uint8_t)(REG_IO_CONTROL >> 8), (uint8_t)REG_IO_CONTROL, (uint8_t)(val >> 8), (uint8_t)val};
    uint16_t crc = calculate_crc(f6, 6); f6[6] = crc & 0xFF; f6[7] = crc >> 8;
    ssize_t _ = serial_.write_raw(f6, 8);
    (void)_;
    std::vector<uint8_t> resp;
    if (read_response(resp, 8)) return true;
    usleep(50000); serial_.flush();
    uint8_t f10[13] = {dev_addr_, FUNC_WRITE_MULTI, (uint8_t)(REG_IO_CONTROL >> 8), (uint8_t)REG_IO_CONTROL, 0x00, 0x01, 0x02, (uint8_t)(val >> 8), (uint8_t)val};
    crc = calculate_crc(f10, 9); f10[9] = crc & 0xFF; f10[10] = crc >> 8;
    ssize_t _2 = serial_.write_raw(f10, 11);
    (void)_2;
    return read_response(resp, 8);
}

uint16_t BmsProtocol::get_u16(const uint8_t* buf, int offset) { return buf[offset] | (buf[offset+1] << 8); }
uint32_t BmsProtocol::get_u32(const uint8_t* buf, int offset) { return get_u16(buf, offset) | (get_u16(buf, offset + 2) << 16); }
int32_t BmsProtocol::get_i32(const uint8_t* buf, int offset) { return static_cast<int32_t>(get_u32(buf, offset)); }

uint16_t BmsProtocol::get_u16(const std::vector<uint8_t>& buf, int offset) { return get_u16(buf.data(), offset); }
uint32_t BmsProtocol::get_u32(const std::vector<uint8_t>& buf, int offset) { return get_u32(buf.data(), offset); }
int32_t BmsProtocol::get_i32(const std::vector<uint8_t>& buf, int offset) { return get_i32(buf.data(), offset); }

} // namespace tws_bms

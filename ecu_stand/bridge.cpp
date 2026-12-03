// Software-only UDP adapter for the fsoc ecu_core Verilator model.
// This is an experimental test fixture, NOT a real-engine controller.
#include "Vecu_core.h"
#include "verilated.h"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace {
constexpr uint8_t Version = 1;
constexpr uint8_t Hello = 1, Reset = 2, Step = 3, Error = 255;
constexpr uint32_t ClockHz = 1000000;
constexpr uint16_t MaxStep = 256, Channels = 4;
constexpr size_t HeaderSize = 24;
using Bytes = std::vector<uint8_t>;

uint16_t get16(const uint8_t *p) {
    return (uint16_t(p[0]) << 8) | p[1];
}
uint32_t get32(const uint8_t *p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) |
           (uint32_t(p[2]) << 8) | p[3];
}
uint64_t get64(const uint8_t *p) {
    return (uint64_t(get32(p)) << 32) | get32(p + 4);
}
void put16(Bytes &b, uint16_t x) {
    b.push_back(uint8_t(x >> 8)); b.push_back(uint8_t(x));
}
void put32(Bytes &b, uint32_t x) {
    put16(b, uint16_t(x >> 16)); put16(b, uint16_t(x));
}
void put64(Bytes &b, uint64_t x) {
    put32(b, uint32_t(x >> 32)); put32(b, uint32_t(x));
}
Bytes packet(uint8_t type, uint64_t session, uint32_t seq, const Bytes &payload) {
    Bytes b{'E', 'S', 'I', 'M', Version, type};
    put16(b, 0); put64(b, session); put32(b, seq);
    put32(b, uint32_t(payload.size()));
    b.insert(b.end(), payload.begin(), payload.end());
    return b;
}
Bytes error(uint64_t session, uint32_t seq, const std::string &message) {
    return packet(Error, session, seq, Bytes(message.begin(), message.end()));
}

class Ecu {
public:
    Ecu() { reset(); }

    void reset() {
        top = std::make_unique<Vecu_core>();
        top->clk = 0;
        top->rst = 1;
        top->crank_in = 0;
        top->csr_idx_wr = top->csr_dat_wr = top->csr_dat_rd = 0;
        top->csr_idx = 0;
        top->csr_din = 0;
        for (int i = 0; i < 5; ++i) cycle();
        top->rst = 0;

        // Fixed test fixture from the existing RTL test approach. These are
        // not VAZ-21126 calibrations and must never drive a real engine.
        writeRegister(4, 720);
        writeRegister(5, 15);
        writeRegister(6, 3000);
        writeRegister(7, 2000);
        writeRegister(8, 300);
        writeRegister(9, 0);
        writeRegister(10, Channels);
        writeRegister(3, 1);
        tick = 0;
    }

    uint64_t now() const { return tick; }
    uint16_t mask() const {
        return uint16_t((top->coil & 15u) | ((top->inj_out & 15u) << 4) |
                        ((top->spark_stb & 15u) << 8) | ((top->sync & 1u) << 12));
    }
    uint16_t rpm() const { return top->rpm; }
    uint16_t angle() const { return top->angle_deg; }

    Bytes advance(uint16_t count, const Bytes &edges) {
        const uint64_t start = tick;
        const uint16_t initial = mask();
        uint16_t current = initial;
        Bytes changes;
        size_t edge = 0;
        for (uint16_t i = 0; i < count; ++i) {
            if (edge < edges.size() && get16(edges.data() + edge) == i) {
                top->crank_in = edges[edge + 2];
                edge += 4;
            }
            cycle();
            const uint16_t next = mask();
            if (next != current) {
                put16(changes, i);
                put16(changes, next);
                current = next;
            }
        }
        tick += count;
        Bytes out;
        put64(out, start); put16(out, count); put16(out, uint16_t(changes.size() / 4));
        put16(out, initial); put16(out, current); put16(out, rpm()); put16(out, angle());
        out.insert(out.end(), changes.begin(), changes.end());
        return out;
    }

private:
    void cycle() {
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
    }
    void writeRegister(uint8_t index, uint32_t value) {
        top->csr_idx = index;
        top->csr_idx_wr = 1;
        cycle();
        top->csr_idx_wr = 0;
        top->csr_din = value;
        top->csr_dat_wr = 1;
        cycle();
        top->csr_dat_wr = 0;
        cycle();
    }
    std::unique_ptr<Vecu_core> top;
    uint64_t tick = 0;
};

bool samePeer(const sockaddr_in &a, const sockaddr_in &b) {
    return a.sin_addr.s_addr == b.sin_addr.s_addr && a.sin_port == b.sin_port;
}
} // namespace

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    if (argc > 2) {
        std::cerr << "usage: ecu_bridge [loopback-port; 0 chooses a free port]\n";
        return 2;
    }
    char *end = nullptr;
    const long port = argc == 2 ? std::strtol(argv[1], &end, 10) : 19026;
    if ((argc == 2 && (*argv[1] == '\0' || *end != '\0')) || port < 0 || port > 65535) {
        std::cerr << "invalid port\n";
        return 2;
    }
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) { std::perror("socket"); return 1; }
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    local.sin_port = htons(uint16_t(port));
    if (bind(fd, reinterpret_cast<sockaddr *>(&local), sizeof(local)) < 0) {
        std::perror("bind"); close(fd); return 1;
    }
    socklen_t localLen = sizeof(local);
    if (getsockname(fd, reinterpret_cast<sockaddr *>(&local), &localLen) < 0) {
        std::perror("getsockname"); close(fd); return 1;
    }
    std::cout << "LISTENING 127.0.0.1:" << ntohs(local.sin_port) << std::endl;

    Ecu ecu;
    bool active = false;
    uint64_t session = 0;
    uint32_t lastSeq = 0;
    sockaddr_in peer{};
    Bytes lastRequest, lastResponse;
    std::vector<uint8_t> buffer(65536);
    for (;;) {
        sockaddr_in from{};
        socklen_t fromLen = sizeof(from);
        const ssize_t len = recvfrom(fd, buffer.data(), buffer.size(), 0,
                                     reinterpret_cast<sockaddr *>(&from), &fromLen);
        if (len < 0) {
            if (errno == EINTR) continue;
            std::perror("recvfrom"); break;
        }
        const size_t n = size_t(len);
        if (n < HeaderSize || std::memcmp(buffer.data(), "ESIM", 4) != 0 ||
            buffer[4] != Version || get16(buffer.data() + 6) != 0 ||
            get32(buffer.data() + 20) != n - HeaderSize) continue;
        const uint8_t type = buffer[5];
        const uint64_t requestSession = get64(buffer.data() + 8);
        const uint32_t seq = get32(buffer.data() + 16);
        const uint8_t *body = buffer.data() + HeaderSize;
        const size_t bodyLen = n - HeaderSize;
        Bytes request(buffer.begin(), buffer.begin() + n);
        Bytes response;
        bool commit = false;

        if (!active) {
            if (type != Hello || seq != 0 || requestSession == 0 || bodyLen != 0) continue;
            active = true;
            session = requestSession;
            peer = from;
            Bytes payload;
            put32(payload, ClockHz); put16(payload, MaxStep); put16(payload, Channels);
            response = packet(Hello | 0x80, session, seq, payload);
            commit = true;
        } else if (!samePeer(peer, from) || requestSession != session) {
            // Single client, local-only test service; do not allow session takeover.
            continue;
        } else if (seq == lastSeq) {
            response = request == lastRequest ? lastResponse : error(session, seq, "sequence reused with different request");
        } else if (lastSeq == std::numeric_limits<uint32_t>::max() || seq != lastSeq + 1) {
            response = error(session, seq, "unexpected sequence");
        } else if (type == Reset && bodyLen == 0) {
            ecu.reset();
            response = packet(Reset | 0x80, session, seq, {});
            commit = true;
        } else if (type == Step) {
            bool valid = bodyLen >= 12;
            uint16_t count = 0, edgeCount = 0;
            if (valid) {
                count = get16(body + 8);
                edgeCount = get16(body + 10);
                valid = get64(body) == ecu.now() && count > 0 && count <= MaxStep &&
                        edgeCount <= count && bodyLen == 12u + size_t(edgeCount) * 4u &&
                        ecu.now() <= std::numeric_limits<uint64_t>::max() - count;
            }
            for (uint16_t i = 0; valid && i < edgeCount; ++i) {
                const uint8_t *e = body + 12 + size_t(i) * 4;
                valid = get16(e) < count && e[2] <= 1 && e[3] == 0 &&
                        (i == 0 || get16(e) > get16(e - 4));
            }
            if (!valid) {
                response = error(session, seq, "invalid step, time, or input edges");
            } else {
                Bytes edges(body + 12, body + bodyLen);
                response = packet(Step | 0x80, session, seq, ecu.advance(count, edges));
                commit = true;
            }
        } else {
            response = error(session, seq, "unknown command or invalid payload");
        }
        if (commit) {
            lastSeq = seq;
            lastRequest = std::move(request);
            lastResponse = response;
        }
        if (!response.empty()) {
            const ssize_t sent = sendto(fd, response.data(), response.size(), 0,
                                        reinterpret_cast<sockaddr *>(&from), fromLen);
            if (sent < 0) std::perror("sendto");
        }
    }
    close(fd);
    return 1;
}

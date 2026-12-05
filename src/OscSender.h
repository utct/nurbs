#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

class OscSender
{
public:
    explicit OscSender(int port = 9000, const char* host = "127.0.0.1")
        : m_port(port)
    {
        m_socket = ::socket(AF_INET, SOCK_DGRAM, 0);
        std::memset(&m_addr, 0, sizeof(m_addr));
        m_addr.sin_family = AF_INET;
        m_addr.sin_port = htons(port);
        inet_pton(AF_INET, host, &m_addr.sin_addr);
    }

    ~OscSender() { if (m_socket >= 0) ::close(m_socket); }

    OscSender(const OscSender&) = delete;
    OscSender& operator=(const OscSender&) = delete;

    int port() const { return m_port; }

    void send(const std::string& address, const std::vector<float>& args)
    {
        if (m_socket < 0) return;

        std::vector<char> packet;
        appendPadded(packet, address);
        appendPadded(packet, "," + std::string(args.size(), 'f'));
        for (float f : args)
        {
            uint32_t bits;
            std::memcpy(&bits, &f, sizeof(bits));
            bits = htonl(bits);
            const char* bytes = reinterpret_cast<const char*>(&bits);
            packet.insert(packet.end(), bytes, bytes + 4);
        }

        // UDP: if nothing is listening the packet is simply dropped
        ::sendto(m_socket, packet.data(), packet.size(), 0,
                 reinterpret_cast<const sockaddr*>(&m_addr), sizeof(m_addr));
    }

private:
    static void appendPadded(std::vector<char>& packet, const std::string& s)
    {
        packet.insert(packet.end(), s.begin(), s.end());
        packet.insert(packet.end(), 4 - (s.size() % 4), '\0');
    }

    int m_port;
    int m_socket = -1;
    sockaddr_in m_addr {};
};

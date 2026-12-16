#include "tcp.hpp"

namespace TCP {
ClientManager::ClientManager() : m_strand(asio::make_strand(m_context)), m_resolver(m_context), m_socket(m_context) {
    m_thread = std::thread([this] { m_context.run(); });
}

ClientManager::~ClientManager() {
    m_context.stop();

    if (m_thread.joinable()) m_thread.join();
}

void ClientManager::TryConnect() {
    m_connecting = true;
    asio::post(m_strand, [this] {
        if (m_stopping || m_connected) return;

        m_resolver.async_resolve(
            "192.168.8.130", "5000",
            asio::bind_executor(m_strand, [this](const asio::error_code &ec, tcp::resolver::results_type endpoints) {
                m_connecting = false;
                if (ec) {
                    // TODO Add error handling
                    return;
                }
                asio::async_connect(
                    m_socket, endpoints,
                    asio::bind_executor(m_strand, [this](const asio::error_code &ec, const tcp::endpoint &) {
                        if (ec) {
                            // TODO Add error handling;
                            return;
                        }
                        m_connected = true;
                        this->ProcessRead();
                    }));
            }));
    });
}

void ClientManager::TryDisconnect() {
    asio::post(m_strand, [this] {
        m_connected = false;
        m_resolver.cancel();

        asio::error_code error;
        m_socket.close(error);

        m_writeQueue.clear();
    });
}

void ClientManager::SendData(const std::span<uint8_t> &data) {
    if (data.size() == 0) return;

    auto dataP = std::make_shared<std::vector<uint8_t>>(data.begin(), data.end());

    asio::post(m_strand, [this, dataP] {
        if (m_stopping || !m_connected) return;

        bool isIdle = m_writeQueue.empty();

        m_writeQueue.push_back(dataP);

        if (isIdle) this->ProcessWrite();
    });
}

void ClientManager::ProcessRead() {
    m_socket.async_read_some(asio::buffer(m_readBuffer),
                             asio::bind_executor(m_strand, [this](const asio::error_code &ec, size_t size) {
                                 if (ec) {
                                     m_connected = false;
                                     return;
                                 }

                                 std::span<uint8_t> data(m_readBuffer.begin(), m_readBuffer.begin() + size);

                                 if (m_dataCallback) m_dataCallback(data);

                                 this->ProcessRead();
                             }));
}

void ClientManager::ProcessWrite() {
    if (!m_connected || m_writeQueue.empty()) return;

    auto data = m_writeQueue.front();

    asio::async_write(m_socket, asio::buffer(*data),
                      asio::bind_executor(m_strand, [this, data](const asio::error_code &ec, size_t) {
                          if (ec) {
                              m_connected = false;
                              return;
                          }

                          m_writeQueue.pop_front();
                          this->ProcessWrite();
                      }));
}
}  // namespace TCP
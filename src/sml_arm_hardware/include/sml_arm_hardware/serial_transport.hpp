#ifndef SML_ARM_HARDWARE__SERIAL_TRANSPORT_HPP_
#define SML_ARM_HARDWARE__SERIAL_TRANSPORT_HPP_

#include <cstddef>
#include <cstdint>
#include <string>

namespace sml_arm_hardware
{

/**
 * @brief Non-blocking POSIX serial transport with raw UART framing and ASYNC_LOW_LATENCY.
 */
class SerialTransport
{
public:
  SerialTransport() = default;
  ~SerialTransport();

  SerialTransport(const SerialTransport &) = delete;
  SerialTransport & operator=(const SerialTransport &) = delete;

  bool open(const std::string & port, int baud_rate, std::string & err_out);
  void close();
  bool is_open() const;

  void flush_input();
  bool write_all(const uint8_t * data, size_t len, std::string & err_out);

  /**
   * @brief Read and CRC-validate the next binary SM frame within timeout_ms.
   * @return 1 if a valid frame was received (msg_type_out, frame_len_out populated),
   *         0 on timeout without a complete valid frame,
   *        -1 on fatal transport I/O error.
   */
  int read_frame(
    uint8_t * out_buf, size_t max_len, uint8_t & msg_type_out, size_t & frame_len_out,
    int timeout_ms, uint64_t & crc_error_count, std::string & err_out);

private:
  enum class RxState
  {
    WAIT_MAGIC_0 = 0,
    WAIT_MAGIC_1,
    WAIT_VERSION,
    WAIT_TYPE,
    READ_PAYLOAD
  };

#ifdef _WIN32
  void * handle_ = nullptr;
  void * rx_event_ = nullptr;
  void * tx_event_ = nullptr;
#else
  int fd_ = -1;
#endif
  RxState rx_state_ = RxState::WAIT_MAGIC_0;
  uint8_t rx_buf_[256] = {};
  size_t rx_idx_ = 0;
  size_t rx_expected_ = 0;
  uint8_t chunk_buf_[512] = {};
  size_t chunk_pos_ = 0;
  size_t chunk_len_ = 0;

  void reset_parser();
};

}  // namespace sml_arm_hardware

#endif  // SML_ARM_HARDWARE__SERIAL_TRANSPORT_HPP_

#include <gtest/gtest.h>
#ifndef _WIN32
#include <pty.h>
#include <termios.h>
#include <unistd.h>
#endif

#include <cstring>
#include <string>

#include "sml_arm_hardware/serial_transport.hpp"
#include "sml_arm_hardware/sml_arm_protocol.h"

namespace
{

TEST(ProtocolTest, FrameSizesAndCrc)
{
  EXPECT_EQ(sml_protocol_frame_size(SML_MSG_CMD_JOINTS), sizeof(SmlArmCommandFrame));
  EXPECT_EQ(sml_protocol_frame_size(SML_MSG_STATE_JOINTS), sizeof(SmlArmStateFrame));
  EXPECT_EQ(sml_protocol_frame_size(SML_MSG_HOME), sizeof(SmlArmControlReqFrame));
  EXPECT_EQ(sml_protocol_frame_size(SML_MSG_ESTOP), sizeof(SmlArmControlReqFrame));
  EXPECT_EQ(sml_protocol_frame_size(SML_MSG_CONFIG_JOINTS), sizeof(SmlArmConfigFrame));
  EXPECT_EQ(sml_protocol_frame_size(SML_MSG_ACK), sizeof(SmlArmAckFrame));
  EXPECT_EQ(sml_protocol_frame_size(0x99U), 0U);

  SmlArmCommandFrame cmd{};
  cmd.magic[0] = SML_PROTOCOL_MAGIC_0;
  cmd.magic[1] = SML_PROTOCOL_MAGIC_1;
  cmd.version = SML_PROTOCOL_VERSION;
  cmd.msg_type = SML_MSG_CMD_JOINTS;
  cmd.seq = 42U;
  cmd.enable_mask = 0x7FU;
  cmd.joint_pos_rad[0] = 0.5f;
  cmd.crc16 = sml_crc16_ccitt(
    reinterpret_cast<const uint8_t *>(&cmd), sizeof(cmd) - sizeof(uint16_t));

  EXPECT_EQ(
    sml_protocol_verify_crc(reinterpret_cast<const uint8_t *>(&cmd), sizeof(cmd)), 1);

  cmd.joint_pos_rad[0] = 0.51f;
  EXPECT_EQ(
    sml_protocol_verify_crc(reinterpret_cast<const uint8_t *>(&cmd), sizeof(cmd)), 0);
}

#ifndef _WIN32
TEST(SerialTransportTest, PtyFrameResyncAndCorruptionRejection)
{
  int master_fd = -1;
  int slave_fd = -1;
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, nullptr, nullptr, nullptr), 0);

  struct termios raw{};
  ::tcgetattr(master_fd, &raw);
  ::cfmakeraw(&raw);
  ::tcsetattr(master_fd, TCSANOW, &raw);

  const std::string slave_path = ::ttyname(slave_fd);
  sml_arm_hardware::SerialTransport tx;
  std::string err;
  ASSERT_TRUE(tx.open(slave_path, 921600, err)) << err;

  // Send leading ASCII chatter + corrupted frame + valid SmlArmStateFrame
  const char * banner = "[OK] SML_ARM_READY\nSMbad";
  ASSERT_EQ(::write(master_fd, banner, std::strlen(banner)), static_cast<ssize_t>(std::strlen(banner)));

  SmlArmStateFrame bad{};
  bad.magic[0] = SML_PROTOCOL_MAGIC_0;
  bad.magic[1] = SML_PROTOCOL_MAGIC_1;
  bad.version = SML_PROTOCOL_VERSION;
  bad.msg_type = SML_MSG_STATE_JOINTS;
  bad.seq = 1U;
  bad.crc16 = 0x1234U;
  ASSERT_EQ(::write(master_fd, &bad, sizeof(bad)), static_cast<ssize_t>(sizeof(bad)));

  SmlArmStateFrame good{};
  good.magic[0] = SML_PROTOCOL_MAGIC_0;
  good.magic[1] = SML_PROTOCOL_MAGIC_1;
  good.version = SML_PROTOCOL_VERSION;
  good.msg_type = SML_MSG_STATE_JOINTS;
  good.seq = 99U;
  good.status_flags = SML_STATUS_HOMED | SML_STATUS_ENABLED;
  good.joint_pos_rad[2] = 0.75f;
  good.crc16 = sml_crc16_ccitt(
    reinterpret_cast<const uint8_t *>(&good), sizeof(good) - sizeof(uint16_t));
  ASSERT_EQ(::write(master_fd, &good, sizeof(good)), static_cast<ssize_t>(sizeof(good)));

  uint8_t buf[256] = {};
  uint8_t mtype = 0U;
  size_t flen = 0U;
  uint64_t crc_errs = 0U;
  int rc = 0;
  for (int attempt = 0; attempt < 10 && rc == 0; ++attempt) {
    rc = tx.read_frame(buf, sizeof(buf), mtype, flen, 50, crc_errs, err);
  }
  EXPECT_EQ(rc, 1);
  EXPECT_EQ(mtype, SML_MSG_STATE_JOINTS);
  EXPECT_EQ(flen, sizeof(SmlArmStateFrame));
  EXPECT_GE(crc_errs, 1U);

  SmlArmStateFrame decoded{};
  std::memcpy(&decoded, buf, sizeof(decoded));
  EXPECT_EQ(decoded.seq, 99U);
  EXPECT_FLOAT_EQ(decoded.joint_pos_rad[2], 0.75f);

  tx.close();
  ::close(slave_fd);
  ::close(master_fd);
}
#endif  // _WIN32

}  // namespace

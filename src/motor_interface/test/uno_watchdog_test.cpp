#include <gtest/gtest.h>

#include <limits>
#include <string>

namespace {
unsigned long nowMs = 0;
unsigned long millis() { return nowMs; }

struct {
  void begin(unsigned long) {}
  bool available() const { return byte >= 0; }
  int read() {
    const int result = byte;
    byte = -1;
    return result;
  }
  int byte = -1;
} Serial;

#include "../firmware/robotSpeedCode/robotSpeedCode.ino"

class UnoWatchdog : public ::testing::Test {
protected:
  void SetUp() override {
    nowMs = 0;
    setup();
    feed("\n");  // Start each case at a frame boundary.
  }

  void feed(const std::string &bytes) {
    for (unsigned char byte : bytes) {
      Serial.byte = byte;
      loop();
    }
  }

  void expectOutputs(int left, int right) {
    EXPECT_EQ(shield.m1, left);
    EXPECT_EQ(shield.m2, right);
  }
};

TEST_F(UnoWatchdog, ValidFramesRefreshTimeoutAndPreservePolarity) {
  expectOutputs(0, 0);
  feed("80,60\n");
  expectOutputs(80, -60);
  nowMs = 450;
  feed("-400,+400\r\n");
  nowMs = 949;
  loop();
  expectOutputs(-400, -400);
  nowMs = 950;
  loop();
  expectOutputs(0, 0);
  feed("5,-7\n");
  expectOutputs(5, 7);
  feed("0,0\n");
  expectOutputs(0, 0);
}

TEST_F(UnoWatchdog, MalformedOutOfRangeAndOverlongFramesStopBothChannels) {
  for (const std::string bad : {"80,\n", "bad,60\n", "80,60x\n", "401,50\n",
                                "5,-401\n", "12345678901234567890123456,1\n"}) {
    feed("80,60\n");
    feed(bad);
    expectOutputs(0, 0);
  }
  feed("80,60\n");
  feed(std::string("1,2\0", 4));
  expectOutputs(0, 0);
  feed("4,5\n");
  expectOutputs(0, 0);
}

TEST_F(UnoWatchdog, PartialTrafficCannotKeepMotorsRunningOrRestartThem) {
  feed("80,60\n");
  nowMs = 490;
  feed("100,");
  nowMs = 500;
  feed("90\n");
  expectOutputs(0, 0);
  feed("100,");
  nowMs += 500;
  feed("90\n");
  expectOutputs(0, 0);
  feed("7,8\n");
  expectOutputs(7, -8);
}

TEST_F(UnoWatchdog, TimerRolloverStillStopsOnDeadline) {
  nowMs = std::numeric_limits<unsigned long>::max() - 100;
  feed("20,30\n");
  nowMs += 499;
  loop();
  expectOutputs(20, -30);
  ++nowMs;
  loop();
  expectOutputs(0, 0);
}
}  // namespace

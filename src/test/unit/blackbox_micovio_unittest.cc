/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <vector>
#include "gtest/gtest.h"

extern "C" {
#include "blackbox/blackbox_micovio.h"
#include "drivers/time.h"
#include "io/asyncfatfs/asyncfatfs.h"
#include "io/micovio.h"
}

static timeMs_t clockMs;
static uint32_t writeLimit;
static uint32_t freeSpace;
static unsigned writeCalls;
static bool delayOpen;
static bool mediaFull;
static afatfsFileCallback_t openCallback;
static afatfsCallback_t closeCallback;
static micoVioStats_t receiver;
static std::vector<uint8_t> bytes;
static std::vector<uint8_t> bflBytes;
static afatfsFilePtr_t const bflHandle = reinterpret_cast<afatfsFilePtr_t>(2);
static afatfsFilePtr_t const handle = reinterpret_cast<afatfsFilePtr_t>(1);

extern "C" {
timeMs_t millis(void) { return clockMs; }
timeUs_t micros(void) { return clockMs * 1000; }
const micoVioStats_t *micoVioGetStats(void) { return &receiver; }
bool afatfs_isFull(void) { return mediaFull; }
afatfsFilesystemState_e afatfs_getFilesystemState(void) { return AFATFS_FILESYSTEM_STATE_READY; }
uint32_t afatfs_getFreeBufferSpace(void) { return freeSpace; }
bool afatfs_fopen(const char *name, const char *mode, afatfsFileCallback_t cb)
{
    EXPECT_STREQ("LOG00042.TLM", name);
    EXPECT_STREQ("ap", mode);
    if (delayOpen) {
        openCallback = cb;
    } else {
        cb(handle);
    }
    return true;
}
bool afatfs_fclose(afatfsFilePtr_t f, afatfsCallback_t cb)
{
    EXPECT_EQ(handle, f);
    EXPECT_FALSE(closeCallback);
    closeCallback = cb;
    return true;
}
uint32_t afatfs_fwrite(afatfsFilePtr_t f, const uint8_t *payload, uint32_t length)
{
    EXPECT_TRUE(f == handle || f == bflHandle);
    EXPECT_LE(length, 512u);
    writeCalls++;
    uint32_t n = std::min(writeLimit, length);
    auto &output = f == bflHandle ? bflBytes : bytes;
    output.insert(output.end(), payload, payload + n);
    return n;
}
int tfp_sprintf(char *s, const char *format, ...)
{
    va_list ap;
    va_start(ap, format);
    int result = vsprintf(s, format, ap);
    va_end(ap);
    return result;
}
}

class MicoVioLogTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        bytes.clear();
        bflBytes.clear();
        mediaFull = false;
        writeLimit = 512;
        freeSpace = 4096;
        writeCalls = 0;
        delayOpen = false;
        openCallback = nullptr;
        closeCallback = nullptr;
        receiver = {};
        receiver.portOpen = true;
        blackboxMicoVioSetHeaderFlush(false);
        blackboxMicoVioStart();
        blackboxMicoVioSetLogNumber(42);
    }
    void normalClose()
    {
        blackboxMicoVioStop();
        for (int i = 0; i < 1000 && !closeCallback; ++i) {
            blackboxMicoVioPoll();
        }
        ASSERT_NE(nullptr, closeCallback);
        EXPECT_FALSE(blackboxMicoVioCanEnd());
        closeCallback();
        closeCallback = nullptr;
        blackboxMicoVioPoll();
        EXPECT_TRUE(blackboxMicoVioCanEnd());
    }
};

TEST_F(MicoVioLogTest, PartialWritesPreserveTwoFramesAcrossClockWrap)
{
    clockMs = 4294967;
    const uint8_t first[] = { 1, 2, 3 };
    const uint8_t second[] = { 4, 5 };
    blackboxMicoVioLogPacket(micros(), first, sizeof(first));
    clockMs += 2;
    blackboxMicoVioLogPacket(micros(), second, sizeof(second));
    blackboxMicoVioPoll();
    writeLimit = 0;
    blackboxMicoVioPoll();
    ASSERT_EQ(21u, blackboxMicoVioGetStats()->queuedBytes);
    writeLimit = 2;
    normalClose();
    size_t offset = 0;
    for (const uint64_t expected : {4294967000ULL, 4294969000ULL}) {
        uint64_t timestamp = 0;
        for (int j = 0; j < 8; j++) {
            timestamp = (timestamp << 8) | bytes.at(offset++);
        }
        EXPECT_EQ(expected, timestamp);
        if (expected == 4294967000ULL) {
            EXPECT_TRUE(std::equal(first, first + sizeof(first), bytes.begin() + offset));
            offset += sizeof(first);
        } else {
            EXPECT_TRUE(std::equal(second, second + sizeof(second), bytes.begin() + offset));
        }
    }
    EXPECT_EQ(2u, blackboxMicoVioGetStats()->receivedPackets);
    EXPECT_EQ(0u, blackboxMicoVioGetStats()->abandonedBytes);
}

TEST_F(MicoVioLogTest, ProtectsBlackboxHeaderAndCacheAndOnlyDropsWholePackets)
{
    uint8_t packet[248] = {};
    for (int i = 0; i < 129; ++i) {
        packet[0] = i;
        blackboxMicoVioLogPacket(micros(), packet, sizeof(packet));
    }
    ASSERT_EQ(32768, blackboxMicoVioGetStats()->queuedBytes);
    ASSERT_EQ(1u, blackboxMicoVioGetStats()->droppedPackets);
    blackboxMicoVioSetHeaderFlush(true);
    blackboxMicoVioPoll();
    blackboxMicoVioPoll();
    EXPECT_EQ(0u, writeCalls);
    blackboxMicoVioSetHeaderFlush(false);
    freeSpace = 512;
    blackboxMicoVioPoll();
    blackboxMicoVioPoll();
    EXPECT_EQ(0u, writeCalls);
    freeSpace = 4096;
    blackboxMicoVioPoll();
    EXPECT_EQ(1u, writeCalls);
    blackboxMicoVioLogPacket(micros(), packet, sizeof(packet));
    normalClose();
    ASSERT_GT(bytes.size(), 32768u + 256u);
    for (int i = 0; i < 129; ++i) {
        EXPECT_EQ(i, bytes.at(i * 256 + 8));
    }
    EXPECT_EQ(130u, blackboxMicoVioGetStats()->receivedPackets);
}

TEST_F(MicoVioLogTest, StalledOpenCannotWriteOldPacketsIntoNextSession)
{
    delayOpen = true;
    const uint8_t byte = 123;
    blackboxMicoVioLogPacket(micros(), &byte, 1);
    blackboxMicoVioPoll();
    ASSERT_TRUE(openCallback);
    blackboxMicoVioStop();
    clockMs += 2000;
    EXPECT_TRUE(blackboxMicoVioCanEnd());
    EXPECT_EQ(9u, blackboxMicoVioGetStats()->abandonedBytes);
    EXPECT_EQ(1u, blackboxMicoVioGetStats()->ioErrors);

    blackboxMicoVioStart();
    blackboxMicoVioSetLogNumber(42);
    openCallback(handle);
    blackboxMicoVioLogPacket(micros(), &byte, 1);
    blackboxMicoVioPoll();
    ASSERT_TRUE(closeCallback);
    closeCallback();
    closeCallback = nullptr;
    blackboxMicoVioPoll();
    EXPECT_TRUE(bytes.empty());
    delayOpen = false;
    normalClose();
    ASSERT_GT(bytes.size(), 9u);
    EXPECT_EQ(byte, bytes[8]);
    EXPECT_EQ(1u, blackboxMicoVioGetStats()->receivedPackets);
}

TEST_F(MicoVioLogTest, FlightLogBytesDrainBeforeTelemetryAndSurvivePartialWrites)
{
    std::vector<uint8_t> expected(16384);
    for (size_t i = 0; i < expected.size(); ++i) {
        expected[i] = (uint8_t)i;
    }
    EXPECT_TRUE(blackboxMicoVioWriteBfl(bflHandle, expected.data(), 1));
    EXPECT_TRUE(blackboxMicoVioWriteBfl(bflHandle, expected.data() + 1, expected.size() - 1));
    EXPECT_EQ(0u, blackboxMicoVioBflSpace());
    EXPECT_TRUE(blackboxMicoVioWriteBfl(bflHandle, expected.data(), 3));
    EXPECT_EQ(3u, blackboxMicoVioGetStats()->bflDroppedBytes);
    blackboxMicoVioLogPacket(micros(), expected.data(), 10);
    blackboxMicoVioSetHeaderFlush(true);
    writeLimit = 101;
    blackboxMicoVioPoll();
    EXPECT_EQ(101u, bflBytes.size());
    EXPECT_TRUE(bytes.empty());

    // Reuse freed FIFO space across the modulo boundary.
    EXPECT_TRUE(blackboxMicoVioWriteBfl(bflHandle, expected.data(), 75));
    for (unsigned i = 0; i < 75; i++) {
        expected.push_back((uint8_t)i);
    }
    blackboxMicoVioSetHeaderFlush(false);
    normalClose();
    EXPECT_EQ(expected, bflBytes);
    EXPECT_EQ(0u, blackboxMicoVioGetStats()->bflQueuedBytes);
}

TEST_F(MicoVioLogTest, FullMediaReleasesFlightLogAndTelemetryQueues)
{
    const uint8_t sample[] = { 1, 2 };
    blackboxMicoVioLogPacket(micros(), sample, sizeof(sample));
    EXPECT_TRUE(blackboxMicoVioWriteBfl(bflHandle, sample, sizeof(sample)));
    mediaFull = true;
    blackboxMicoVioPoll();
    blackboxMicoVioStop();
    blackboxMicoVioPoll();
    EXPECT_TRUE(blackboxMicoVioCanEnd());
    EXPECT_EQ(1u, blackboxMicoVioGetStats()->ioErrors);
    EXPECT_EQ(10u, blackboxMicoVioGetStats()->abandonedBytes);
    EXPECT_EQ(2u, blackboxMicoVioGetStats()->bflDroppedBytes);
    EXPECT_EQ(0u, writeCalls);
}

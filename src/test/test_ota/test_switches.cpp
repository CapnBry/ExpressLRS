/**
 * This file is part of ExpressLRS
 * See https://github.com/AlessandroAU/ExpressLRS
 *
 * Unit tests for over the air packet encoding, decoding and associated utilities
 *
 * Entry point is setup_switches()
 */


#include <cstdint>
#include <iostream>
#include <unity.h>

#include "CRSFEndpoint.h"
#include "POWERMGNT.h"
#include "common.h"
#include "crsf_sysmocks.h"
#include "targets.h"

#include <OTA.h>

class MockEndpoint : public CRSFEndpoint
{
public:
    MockEndpoint() : CRSFEndpoint((crsf_addr_e)1) {}
    void handleMessage(const crsf_header_t *message) override {}
};
CRSFEndpoint *crsfEndpoint = new MockEndpoint();

uint32_t ChannelData[CRSF_NUM_CHANNELS];      // Current state of channels, CRSF format

static void resetTestChannelData()
{
    for (auto &ch : ChannelData)
        ch = CRSF_CHANNEL_VALUE_UNSET;
}

void test_crsf_endpoints()
{
    // Validate 988us and 2012us convert to approprate CRSF values. Spoiler: They don't
    TEST_ASSERT_EQUAL(-1024, Us_to_OpenTx(US_CHANNEL_VALUE_STD_MIN));
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_STD_MIN+1, OpenTx_to_Crsf(-1024)); // NOTE: 988 comes from OpenTX as 173, not 172!
    TEST_ASSERT_EQUAL(1024, Us_to_OpenTx(US_CHANNEL_VALUE_STD_MAX));
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_STD_MAX, OpenTx_to_Crsf(1024));

    // Validate CRSF values convert to their expected values in OpenTX
    TEST_ASSERT_EQUAL(US_CHANNEL_VALUE_STD_MIN, Crsf_to_OpenTx_to_Us(CRSF_CHANNEL_VALUE_STD_MIN));
    TEST_ASSERT_EQUAL(US_CHANNEL_VALUE_STD_MAX-1, Crsf_to_OpenTx_to_Us(CRSF_CHANNEL_VALUE_STD_MAX)); // NOTE: Feeding the 2012 CRSF value back into OpenTX would give 2011

    // Validate CRSF values convert to their expected values in Betaflight
    TEST_ASSERT_EQUAL(US_CHANNEL_VALUE_STD_MIN, Crsf_to_BfUs(CRSF_CHANNEL_VALUE_STD_MIN));
    TEST_ASSERT_EQUAL(US_CHANNEL_VALUE_STD_MAX, Crsf_to_BfUs(CRSF_CHANNEL_VALUE_STD_MAX));

    // Validate important values are still the same value when mapped and umapped from their 10-bit representations
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_STD_MIN,  Crsf_to_Uint10_to_Crsf(CRSF_CHANNEL_VALUE_STD_MIN));
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_1000, Crsf_to_Uint10_to_Crsf(CRSF_CHANNEL_VALUE_1000));
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_MID,  Crsf_to_Uint10_to_Crsf(CRSF_CHANNEL_VALUE_MID));
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_2000, Crsf_to_Uint10_to_Crsf(CRSF_CHANNEL_VALUE_2000));
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_STD_MAX,  Crsf_to_Uint10_to_Crsf(CRSF_CHANNEL_VALUE_STD_MAX));
}

void test_crsfToBit()
{
    TEST_ASSERT_EQUAL(0, CRSF_to_BIT(CRSF_CHANNEL_VALUE_1000));
    TEST_ASSERT_EQUAL(1, CRSF_to_BIT(CRSF_CHANNEL_VALUE_2000));
}

void test_bitToCrsf()
{
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_1000, BIT_to_CRSF(0));
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_2000, BIT_to_CRSF(1));
}

void test_crsfToN()
{
    TEST_ASSERT_EQUAL(0, CRSF_to_N(CRSF_CHANNEL_VALUE_STD_MIN, 64));
    TEST_ASSERT_EQUAL(0, CRSF_to_N(CRSF_CHANNEL_VALUE_1000, 64));
    TEST_ASSERT_EQUAL(0b100000, CRSF_to_N(CRSF_CHANNEL_VALUE_MID, 64));
    TEST_ASSERT_EQUAL(0b111111, CRSF_to_N(CRSF_CHANNEL_VALUE_2000, 64));
    TEST_ASSERT_EQUAL(0b111111, CRSF_to_N(CRSF_CHANNEL_VALUE_STD_MAX, 64));

    TEST_ASSERT_EQUAL(0, CRSF_to_N(CRSF_CHANNEL_VALUE_STD_MIN, 128));
    TEST_ASSERT_EQUAL(0, CRSF_to_N(CRSF_CHANNEL_VALUE_1000, 128));
    TEST_ASSERT_EQUAL(0b1000000, CRSF_to_N(CRSF_CHANNEL_VALUE_MID, 128));
    TEST_ASSERT_EQUAL(0b1111111, CRSF_to_N(CRSF_CHANNEL_VALUE_2000, 128));
    TEST_ASSERT_EQUAL(0b1111111, CRSF_to_N(CRSF_CHANNEL_VALUE_STD_MAX, 128));
}

void test_nToCrsf()
{
    // 6-bit
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_1000, N_to_CRSF(0, 63));
    TEST_ASSERT_EQUAL(1004, N_to_CRSF(0b100000, 63));
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_2000, N_to_CRSF(0b111111, 63));

    // 7-bit
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_1000, N_to_CRSF(0, 127));
    TEST_ASSERT_EQUAL(997, N_to_CRSF(0b1000000, 127));
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_2000, N_to_CRSF(0b1111111, 127));
}

// ------------------------------------------------
// Test the hybrid8 encoding/decoding

// Check the 5 analog bytes are RrLsb: 4x base 821 big-endian, with the low bit of one channel in the high bit
// and the others rounded up or down before halving
static void assertRrLsbPacked(uint32_t const *channels, uint8_t nonce, uint8_t const *actual)
{
    static const uint8_t CHANNEL_FOR_NONCE[8] = { 1, 1, 2, 3, 0, 0, 1, 2 };
    static const uint8_t ROUND_UP_FOR_NONCE[8][4] = {
        { 0, 0, 0, 0 },
        { 1, 0, 1, 1 },
        { 0, 1, 0, 0 },
        { 1, 0, 0, 0 },
        { 0, 1, 1, 1 },
        { 0, 0, 0, 0 },
        { 0, 0, 1, 1 },
        { 1, 1, 0, 0 }
    };
    TEST_ASSERT_LESS_THAN(8, nonce);
    uint64_t packed = 0;
    for (unsigned ch = 0; ch < 4; ++ch)
        packed = packed * 821 + (channels[ch] - CRSF_CHANNEL_VALUE_STD_MIN + ROUND_UP_FOR_NONCE[nonce][ch]) / 2;
    packed |= (uint64_t)((channels[CHANNEL_FOR_NONCE[nonce]] - CRSF_CHANNEL_VALUE_STD_MIN) & 1) << 39;
    uint8_t expected[5];
    for (unsigned i = 0; i < 5; ++i)
        expected[i] = packed >> (8 * (4 - i));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, 5);
}

/* Check the hybrid 8 encoding of a packet for OTA tx
*/
void test_encodingHybrid8(bool highResChannel)
{
    constexpr uint8_t N_SWITCHES = 8;
    uint8_t UID[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
    uint8_t TXdataBuffer[OTA4_PACKET_SIZE] = {0};
    OTA_Packet_s * const otaPktPtr = (OTA_Packet_s *)TXdataBuffer;

    // Define the input data
    // 4 channels of 11-bit analog data
    ChannelData[0] = 0x0123 & 0b11111111111;
    ChannelData[1] = 0x4567 & 0b11111111111;
    ChannelData[2] = 0x89AB & 0b11111111111;
    ChannelData[3] = 0xCDEF & 0b11111111111;

    OTA_Packet8_s ota;
    OTA_Channels_4x10 ch;
    switch (OtaNonce)
    {
        case sizeof(ota.rc):
        break;
        case 13:
        break;
        case 17:
        break;
        case sizeof(ch):
        break;
        case 8:
        break;
    }
    // 8 switches
    for(int i = 0; i < N_SWITCHES; i++) {
        constexpr int CHANNELS[] =
            { CRSF_CHANNEL_VALUE_1000, CRSF_CHANNEL_VALUE_MID, CRSF_CHANNEL_VALUE_2000 };
        ChannelData[4+i] = CHANNELS[i % 3];
    }

    // set the nextSwitchIndex so we know which switch to expect in the packet
    if (highResChannel)
        OtaSetHybrid8NextSwitchIndex(7-1);
    else
        OtaSetHybrid8NextSwitchIndex(3-1);

    // encode it
    OtaNonce = 1;
    OtaUpdateSerializers(smHybridOr16ch, OTA4_PACKET_SIZE);
    OtaPackChannelData(otaPktPtr, ChannelData, false);

    // check it looks right
    // 1st byte is CRC & packet type
    uint8_t header = PACKET_TYPE_RCDATA;
    TEST_ASSERT_EQUAL(header, TXdataBuffer[0]);

    assertRrLsbPacked(ChannelData, OtaNonce, &TXdataBuffer[1]);

    // byte 6 is the switch encoding
    TEST_ASSERT_EQUAL(CRSF_to_BIT(ChannelData[4+0]), TXdataBuffer[6] >> 7);
    // top bit is undefined
    // expect switch 0 in bit 6
    // index-1 in 3-5
    // value in 0,1,2[,3]
    if (highResChannel)
    {
        TEST_ASSERT_EQUAL(7, ((TXdataBuffer[6] & 0b110000)>>3) + 1);
        TEST_ASSERT_EQUAL(CRSF_to_N(ChannelData[4+7], 16), TXdataBuffer[6] & 0b1111);
    }
    else
    {
        TEST_ASSERT_EQUAL(3, ((TXdataBuffer[6] & 0b111000)>>3) + 1);
        TEST_ASSERT_EQUAL(CRSF_to_N(ChannelData[4+3], 6), TXdataBuffer[6] & 0b0111);
    }
}

void test_encodingHybrid8_3()
{
    test_encodingHybrid8(false);
}

void test_encodingHybrid8_7()
{
    test_encodingHybrid8(true);
}

/* Check the decoding of a packet after rx
*/
void test_decodingHybrid8(uint8_t forceSwitch, uint8_t switchval)
{
    constexpr uint8_t N_SWITCHES = 8;
    uint8_t UID[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
    uint8_t TXdataBuffer[OTA4_PACKET_SIZE] = {0};
    OTA_Packet_s * const otaPktPtr = (OTA_Packet_s *)TXdataBuffer;
    uint32_t ChannelsIn[16];
    TEST_ASSERT_EQUAL(sizeof(ChannelData), sizeof(ChannelsIn));

    // Define the input data
    // 4 channels of 11-bit analog data
    ChannelData[0] = 0x0123 & 0b11111111111;
    ChannelData[1] = 0x4567 & 0b11111111111;
    ChannelData[2] = 0x89AB & 0b11111111111;
    ChannelData[3] = 0xCDEF & 0b11111111111;

    // 8 switches
    for(int i = 0; i < N_SWITCHES; i++) {
        constexpr int CHANNELS[] =
            { CRSF_CHANNEL_VALUE_1000, CRSF_CHANNEL_VALUE_MID, CRSF_CHANNEL_VALUE_2000 };
        ChannelData[4+i] = CHANNELS[i % 3];
    }
    if (forceSwitch == 0)
        ChannelData[4+forceSwitch] = BIT_to_CRSF(switchval);
    else if (forceSwitch == 7)
        ChannelData[4+forceSwitch] = N_to_CRSF(switchval, 15);
    else
        ChannelData[4+forceSwitch] = SWITCH3b_to_CRSF(switchval);

    // set the nextSwitchIndex so we know which switch to expect in the packet
    if (forceSwitch == 0)
        OtaSetHybrid8NextSwitchIndex(0);
    else
        OtaSetHybrid8NextSwitchIndex(forceSwitch-1);

    // Save the channels since they go into the same place
    memcpy(ChannelsIn, ChannelData, sizeof(ChannelData));
    // use the encoding method to pack it into TXdataBuffer
    OtaUpdateSerializers(smHybridOr16ch, OTA4_PACKET_SIZE);
    OtaPackChannelData(otaPktPtr, ChannelData, false);

    // run the decoder, results in crsf->PackedRCdataOut
    OtaUnpackChannelData(otaPktPtr, ChannelData);

    // compare the unpacked results with the input data
    TEST_ASSERT_UINT_WITHIN(1, ChannelsIn[0], ChannelData[0]);
    TEST_ASSERT_UINT_WITHIN(1, ChannelsIn[1], ChannelData[1]);
    TEST_ASSERT_UINT_WITHIN(1, ChannelsIn[2], ChannelData[2]);
    TEST_ASSERT_UINT_WITHIN(1, ChannelsIn[3], ChannelData[3]);

    TEST_ASSERT_EQUAL(ChannelsIn[4+0], ChannelData[4]); // Switch 0 is sent on every packet
    if (forceSwitch == 7)
        TEST_ASSERT_EQUAL(ChannelsIn[4+forceSwitch], ChannelData[11]); // We forced switch 1 to be sent as the sequential field
    else if (forceSwitch != 0)
        TEST_ASSERT_EQUAL(ChannelData[4+forceSwitch], ChannelData[4+forceSwitch]);
}

void test_decodingHybrid8_all()
{
    // Switch 0 is 2 pos
    test_decodingHybrid8(0, 0);
    test_decodingHybrid8(0, 1);
    // Switch X in 6-pos mode (includes 3-pos low/high)
    for (uint8_t val=0; val<6; ++val)
        test_decodingHybrid8(3, val);
    // // Switch X in 3-pos mode center
    // test_decodingHybrid8(3, 7);
    // // Switch 7 is 16 pos
    // for (uint8_t val=0; val<16; ++val)
    //     test_decodingHybrid8(7, val);
}

void test_channelDataComplete_hybrid8()
{
    OtaUpdateSerializers(smHybridOr16ch, OTA4_PACKET_SIZE);
    resetTestChannelData();
    OtaResetChannelDataComplete();

    for (int i = 0; i < 12; ++i)
        ChannelData[i] = CRSF_CHANNEL_VALUE_MID;
    for (int i = 12; i < CRSF_NUM_CHANNELS; ++i)
        ChannelData[i] = CRSF_CHANNEL_VALUE_UNSET;

    TEST_ASSERT_TRUE(OtaIsChannelDataComplete(ChannelData));
}

void test_channelDataComplete_wide8ch()
{
    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);
    resetTestChannelData();
    OtaResetChannelDataComplete();

    for (int i = 0; i < 8; ++i)
        ChannelData[i] = CRSF_CHANNEL_VALUE_MID;

    TEST_ASSERT_TRUE(OtaIsChannelDataComplete(ChannelData));

    resetTestChannelData();
    OtaResetChannelDataComplete();
    for (int i = 0; i < 7; ++i)
        ChannelData[i] = CRSF_CHANNEL_VALUE_MID;

    TEST_ASSERT_FALSE(OtaIsChannelDataComplete(ChannelData));
}

void test_channelDataComplete_12ch()
{
    OtaUpdateSerializers(sm12ch, OTA8_PACKET_SIZE);
    resetTestChannelData();
    OtaResetChannelDataComplete();

    for (int i = 0; i < 12; ++i)
        ChannelData[i] = CRSF_CHANNEL_VALUE_MID;

    TEST_ASSERT_TRUE(OtaIsChannelDataComplete(ChannelData));
}

void test_channelDataComplete_16ch()
{
    OtaUpdateSerializers(smHybridOr16ch, OTA8_PACKET_SIZE);
    resetTestChannelData();
    OtaResetChannelDataComplete();

    for (int i = 0; i < 15; ++i)
        ChannelData[i] = CRSF_CHANNEL_VALUE_MID;
    TEST_ASSERT_FALSE(OtaIsChannelDataComplete(ChannelData));

    ChannelData[15] = CRSF_CHANNEL_VALUE_MID;
    TEST_ASSERT_TRUE(OtaIsChannelDataComplete(ChannelData));
}

// Expected channel range per mode: 0-based channels up to lastChannel, plus CH14 (arm status)
static void assertChannelsInMode(uint8_t lastChannel)
{
    for (uint8_t ch = 0; ch < 16; ++ch)
    {
        const bool expected = ch <= lastChannel || ch == 13;
        TEST_ASSERT_EQUAL_MESSAGE(expected, OtaIsChannelInCurrentMode(ch), "channel");
    }
}

void test_channelInCurrentMode()
{
    OtaUpdateSerializers(smHybridOr16ch, OTA4_PACKET_SIZE); // Hybrid8
    assertChannelsInMode(11);

    OtaUpdateSerializers(smWideOr8ch, OTA4_PACKET_SIZE); // HybridWide
    assertChannelsInMode(11);

    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE); // Full res 8ch
    assertChannelsInMode(7);

    OtaUpdateSerializers(sm12ch, OTA8_PACKET_SIZE); // Full res 12ch
    assertChannelsInMode(11);

    OtaUpdateSerializers(smHybridOr16ch, OTA8_PACKET_SIZE); // Full res 16ch
    assertChannelsInMode(15);
}

// TXs before 4.2 do not send the 12ch bit in the SYNC, so the RX unpacks their 12ch packets in 8ch mode
void test_channelInCurrentMode_12chFromOldTx()
{
    OTA_Packet8_s low = {};
    OTA_Packet8_s high = {};
    uint32_t channelsIn[CRSF_NUM_CHANNELS];
    for (unsigned ch = 0; ch < CRSF_NUM_CHANNELS; ++ch)
        channelsIn[ch] = 200 + ch * 100;

    // TX side
    OtaUpdateSerializers(sm12ch, OTA8_PACKET_SIZE);
    OtaSetFullResNextChannelSet(false);
    OtaPackChannelData((OTA_Packet_s *)&low, channelsIn, false);
    OtaPackChannelData((OTA_Packet_s *)&high, channelsIn, false);

    // RX side, high channels received first: not complete until CH5-CH8 have arrived too
    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);
    resetTestChannelData();
    OtaResetChannelDataComplete();
    OtaUnpackChannelData((OTA_Packet_s *)&high, ChannelData);
    assertChannelsInMode(11);
    TEST_ASSERT_FALSE(OtaIsChannelDataComplete(ChannelData));
    OtaUnpackChannelData((OTA_Packet_s *)&low, ChannelData);
    assertChannelsInMode(11);
    TEST_ASSERT_TRUE(OtaIsChannelDataComplete(ChannelData));
    for (unsigned ch = 0; ch < 12; ++ch)
        TEST_ASSERT_EQUAL(channelsIn[ch], ChannelData[ch]);

    // A reconnect starts again as 8ch, and stays there for a TX that really is in 8ch mode
    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);
    assertChannelsInMode(7);
    OTA_Packet8_s packet8ch = {};
    OtaPackChannelData((OTA_Packet_s *)&packet8ch, channelsIn, false);
    OtaUnpackChannelData((OTA_Packet_s *)&packet8ch, ChannelData);
    assertChannelsInMode(7);
}

/* Check the HybridWide encoding of a packet for OTA tx
*/
void test_encodingHybridWide(uint8_t nonce)
{
    uint8_t UID[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
    uint8_t TXdataBuffer[OTA4_PACKET_SIZE] = {0};
    OTA_Packet_s * const otaPktPtr = (OTA_Packet_s *)TXdataBuffer;
    uint32_t ChannelsIn[16];
    TEST_ASSERT_EQUAL(sizeof(ChannelData), sizeof(ChannelsIn));

    // Define the input data
    // 4 channels of 11-bit analog data
    ChannelData[0] = 0x0123 & 0b11111111111;
    ChannelData[1] = 0x4567 & 0b11111111111;
    ChannelData[2] = 0x89AB & 0b11111111111;
    ChannelData[3] = 0xCDEF & 0b11111111111;

    // 8 switches
    constexpr int N_SWITCHES = 8;
    for(int i = 0; i < N_SWITCHES; i++) {
        constexpr unsigned CHANNELS[] =
            { CRSF_CHANNEL_VALUE_1000, CRSF_CHANNEL_VALUE_MID, CRSF_CHANNEL_VALUE_2000 };
        ChannelData[4+i] = CHANNELS[i % 3];
    }

    // Uplink data
    linkStats.uplink_TX_Power = 3; // 100mW

    // Save the channels since they go into the same place
    memcpy(ChannelsIn, ChannelData, sizeof(ChannelData));
    // encode it
    OtaUpdateSerializers(smWideOr8ch, OTA4_PACKET_SIZE);
    OtaNonce = nonce;
    OtaPackChannelData(otaPktPtr, ChannelData, nonce % 2);

    // check it looks right
    // 1st byte is CRC & packet type
    uint8_t header = PACKET_TYPE_RCDATA;
    TEST_ASSERT_EQUAL(header, TXdataBuffer[0]);

    assertRrLsbPacked(ChannelsIn, nonce, &TXdataBuffer[1]);

    // byte 6 is the switches encoded
    uint8_t switches = TXdataBuffer[6];
    uint8_t switchIdx = nonce % 8;

    // High bit should be AUX1
    TEST_ASSERT_EQUAL(CRSF_to_BIT(ChannelsIn[4]), switches >> 7);
    // bit 6 should be the telemetryack bit
    TEST_ASSERT_EQUAL(nonce % 2, (switches >> 6) & 1);

    // If slot 7, the uplink_TX_Power should be in the low 6 bits
    if (switchIdx == 7)
        TEST_ASSERT_EQUAL(linkStats.uplink_TX_Power, switches & 0b111111);
    else
    {
        uint16_t ch = ChannelData[5+switchIdx];
        TEST_ASSERT_EQUAL(CRSF_to_N(ch, 64), switches & 0b111111); // 6-bit
    }
}

void test_encodingHybridWide_low()
{
    constexpr int N_SWITCHES = 8;
    for (int i=0; i<N_SWITCHES; ++i)
        test_encodingHybridWide(i);
}

/* Check the decoding of a packet after rx in HybridWide mode
*/
void test_decodingHybridWide(uint8_t nonce, uint8_t forceSwitch, uint16_t forceVal)
{
    uint8_t UID[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
    uint8_t TXdataBuffer[OTA4_PACKET_SIZE] = {0};
    OTA_Packet_s * const otaPktPtr = (OTA_Packet_s *)TXdataBuffer;
    uint32_t ChannelsIn[16];
    TEST_ASSERT_EQUAL(sizeof(ChannelData), sizeof(ChannelsIn));

    // Define the input data
    // 4 channels of 11-bit analog data
    ChannelData[0] = 0x0123 & 0b11111111111;
    ChannelData[1] = 0x4567 & 0b11111111111;
    ChannelData[2] = 0x89AB & 0b11111111111;
    ChannelData[3] = 0xCDEF & 0b11111111111;

    // 8 switches
    constexpr int N_SWITCHES = 8;
    for(int i = 0; i < N_SWITCHES; i++) {
        constexpr unsigned CHANNELS[] =
            { CRSF_CHANNEL_VALUE_1000, CRSF_CHANNEL_VALUE_MID, CRSF_CHANNEL_VALUE_2000 };
        if (i == forceSwitch)
            ChannelData[4+i] = forceVal;
        else
            ChannelData[4+i] = CHANNELS[i % 3];
    }

    // Uplink data
    linkStats.uplink_TX_Power = 3; // 100mW

    // Save the channels since they go into the same place
    memcpy(ChannelsIn, ChannelData, sizeof(ChannelData));
    // encode it
    OtaUpdateSerializers(smWideOr8ch, OTA4_PACKET_SIZE);
    OtaNonce = nonce;
    OtaPackChannelData(otaPktPtr, ChannelData, nonce % 2);

    // Clear the LinkStatistics to receive it from the encoding
    linkStats.uplink_TX_Power = 0;

    // run the decoder, results in crsf->PackedRCdataOut
    bool telemResult = OtaUnpackChannelData(otaPktPtr, ChannelData);

    // compare the unpacked results with the input data
    TEST_ASSERT_UINT_WITHIN(1, ChannelsIn[0], ChannelData[0]);
    TEST_ASSERT_UINT_WITHIN(1, ChannelsIn[1], ChannelData[1]);
    TEST_ASSERT_UINT_WITHIN(1, ChannelsIn[2], ChannelData[2]);
    TEST_ASSERT_UINT_WITHIN(1, ChannelsIn[3], ChannelData[3]);

    // Switch 0 is sent on every packet
    TEST_ASSERT_EQUAL(ChannelData[4], ChannelData[4]);

    uint8_t switchIdx = nonce % 8;
    // Validate the telemResult was unpacked properly
    TEST_ASSERT_EQUAL(telemResult, nonce % 2);

    if (switchIdx == 7)
    {
        TEST_ASSERT_EQUAL(linkStats.uplink_TX_Power, 3);
    }
    else
    {
        TEST_ASSERT_EQUAL(N_to_CRSF(CRSF_to_N(ChannelData[5+switchIdx], 64), 63), ChannelData[5+switchIdx]);
    }
}

void fullres_fillChannelData()
{
    // Define the input data
    // 16 channels of 11-bit analog data
    ChannelData[0] = 0x0123 & 0b11111111111;
    ChannelData[1] = 0x4567 & 0b11111111111;
    ChannelData[2] = 0x89AB & 0b11111111111;
    ChannelData[3] = 0xCDEF & 0b11111111111;
    ChannelData[4] = 0x3210 & 0b11111111111;
    ChannelData[5] = 0x7654 & 0b11111111111;
    ChannelData[6] = 0xBA98 & 0b11111111111;
    ChannelData[7] = 0xFEDC & 0b11111111111;

    ChannelData[8]  = 0x2301 & 0b11111111111;
    ChannelData[9]  = 0x6745 & 0b11111111111;
    ChannelData[10] = 0xAB89 & 0b11111111111;
    ChannelData[11] = 0xEFCD & 0b11111111111;
    ChannelData[12] = 0x1023 & 0b11111111111;
    ChannelData[13] = 0x5476 & 0b11111111111;
    ChannelData[14] = 0x98BA & 0b11111111111;
    ChannelData[15] = 0xDCFE & 0b11111111111;

    // Full res is limited to the CRSF range
    for (auto &ch : ChannelData)
        ch = std::min(ch, (uint32_t)CRSF_CHANNEL_VALUE_EXT_MAX);
}

// Check 5 bytes of full res channels: 4x 10 bits big-endian, all rounded up before halving if the nonce has odd parity
static void assertFullresPacked(uint32_t const *channels, uint8_t nonce, uint8_t const *actual)
{
    uint64_t packed = 0;
    for (unsigned ch = 0; ch < 4; ++ch)
        packed = (packed << 10) | ((channels[ch] + __builtin_parity(nonce)) / 2);
    uint8_t expected[5];
    for (unsigned i = 0; i < 5; ++i)
        expected[i] = packed >> (8 * (4 - i));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, 5);
}

void test_encodingFullresPowerLevels()
{
    uint8_t TXdataBuffer[OTA8_PACKET_SIZE] = {0};
    OTA_Packet_s * const otaPktPtr = (OTA_Packet_s *)TXdataBuffer;
    uint32_t ChannelsIn[16];
    TEST_ASSERT_EQUAL(sizeof(ChannelData), sizeof(ChannelsIn));

    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);

    for (uint8_t pwr=PWR_10mW; pwr<PWR_COUNT; ++pwr)
    {
        memset(TXdataBuffer, 0, sizeof(TXdataBuffer));
        fullres_fillChannelData();

        // This is what we're testing here, just the power
        uint8_t crsfPower = powerToCrsfPower((PowerLevels_e)pwr);
        linkStats.uplink_TX_Power = crsfPower;

        OtaPackChannelData(otaPktPtr, ChannelData, false);
        OtaUnpackChannelData(otaPktPtr, ChannelData);

        TEST_ASSERT_EQUAL(crsfPower, linkStats.uplink_TX_Power);
    }
}

void test_encodingFullres8ch()
{
    uint8_t TXdataBuffer[OTA8_PACKET_SIZE] = {0};
    OTA_Packet_s * const otaPktPtr = (OTA_Packet_s *)TXdataBuffer;
    uint32_t ChannelsIn[16];
    TEST_ASSERT_EQUAL(sizeof(ChannelData), sizeof(ChannelsIn));

    fullres_fillChannelData();
    linkStats.uplink_TX_Power = PWR_250mW;

    // Save the channels since they go into the same place
    memcpy(ChannelsIn, ChannelData, sizeof(ChannelData));
    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);
    OtaPackChannelData(otaPktPtr, ChannelData, false);

    // Low 4ch (CH1-CH4)
    assertFullresPacked(&ChannelsIn[0], OtaNonce, &TXdataBuffer[offsetof(OTA_Packet8_s, rc.chLow)]);
    // High 4ch (CH5-CH8)
    assertFullresPacked(&ChannelsIn[4], OtaNonce, &TXdataBuffer[offsetof(OTA_Packet8_s, rc.chHigh)]);

    // Check the header bits
    TEST_ASSERT_EQUAL(PACKET_TYPE_RCDATA, otaPktPtr->full.rc.packetType);
    TEST_ASSERT_EQUAL(false, otaPktPtr->full.rc.stubbornAck);
    TEST_ASSERT_EQUAL(PWR_250mW, otaPktPtr->full.rc.uplinkPower + 1);
    TEST_ASSERT_EQUAL(false, otaPktPtr->full.rc.isHighAux);
    TEST_ASSERT_EQUAL(CRSF_to_BIT(ChannelsIn[4]), otaPktPtr->full.rc.isArmed);
}

void test_encodingFullres16ch()
{
    uint8_t TXdataBuffer[OTA8_PACKET_SIZE] = {0};
    OTA_Packet_s * const otaPktPtr = (OTA_Packet_s *)TXdataBuffer;
    uint32_t ChannelsIn[16];
    TEST_ASSERT_EQUAL(sizeof(ChannelData), sizeof(ChannelsIn));

    fullres_fillChannelData();

    // Save the channels since they go into the same place
    memcpy(ChannelsIn, ChannelData, sizeof(ChannelData));
    OtaUpdateSerializers(smHybridOr16ch, OTA8_PACKET_SIZE);
    OtaSetFullResNextChannelSet(false);

    // ** PACKET ONE **
    memset(TXdataBuffer, 0, sizeof(TXdataBuffer)); // must be zeroed before packing
    OtaPackChannelData(otaPktPtr, ChannelData, false);
    // Low 4ch (CH1-CH4)
    assertFullresPacked(&ChannelsIn[0], OtaNonce, &TXdataBuffer[offsetof(OTA_Packet8_s, rc.chLow)]);
    // High 4ch, includes AUX1 (CH5-CH8)
    assertFullresPacked(&ChannelsIn[4], OtaNonce, &TXdataBuffer[offsetof(OTA_Packet8_s, rc.chHigh)]);

    // ** PACKET TWO **
    memset(TXdataBuffer, 0, sizeof(TXdataBuffer)); // must be zeroed before packing
    OtaPackChannelData(otaPktPtr, ChannelData, false);
    // Low 4ch (CH9-CH12)
    assertFullresPacked(&ChannelsIn[8], OtaNonce, &TXdataBuffer[offsetof(OTA_Packet8_s, rc.chLow)]);
    // High 4ch (CH13-CH16)
    assertFullresPacked(&ChannelsIn[12], OtaNonce, &TXdataBuffer[offsetof(OTA_Packet8_s, rc.chHigh)]);
}

void test_encodingFullres12ch()
{
    uint8_t TXdataBuffer[OTA8_PACKET_SIZE] = {0};
    OTA_Packet_s * const otaPktPtr = (OTA_Packet_s *)TXdataBuffer;
    uint32_t ChannelsIn[16];
    TEST_ASSERT_EQUAL(sizeof(ChannelData), sizeof(ChannelsIn));

    fullres_fillChannelData();

    // Save the channels since they go into the same place
    memcpy(ChannelsIn, ChannelData, sizeof(ChannelData));
    OtaUpdateSerializers(sm12ch, OTA8_PACKET_SIZE);
    OtaSetFullResNextChannelSet(false);

    // ** PACKET ONE **
    memset(TXdataBuffer, 0, sizeof(TXdataBuffer)); // must be zeroed before packing
    OtaPackChannelData(otaPktPtr, ChannelData, false);
    // Low 4ch (CH1-CH4)
    assertFullresPacked(&ChannelsIn[0], OtaNonce, &TXdataBuffer[offsetof(OTA_Packet8_s, rc.chLow)]);
    // High 4ch (CH5-CH8)
    assertFullresPacked(&ChannelsIn[4], OtaNonce, &TXdataBuffer[offsetof(OTA_Packet8_s, rc.chHigh)]);

    // ** PACKET TWO **
    memset(TXdataBuffer, 0, sizeof(TXdataBuffer)); // must be zeroed before packing
    OtaPackChannelData(otaPktPtr, ChannelData, false);
    // Low 4ch (CH1-CH4)
    assertFullresPacked(&ChannelsIn[0], OtaNonce, &TXdataBuffer[offsetof(OTA_Packet8_s, rc.chLow)]);
    // Other high 4ch (CH9-CH12)
    assertFullresPacked(&ChannelsIn[8], OtaNonce, &TXdataBuffer[offsetof(OTA_Packet8_s, rc.chHigh)]);
}

void test_decodingFullres16chLow()
{
    uint8_t TXdataBuffer[OTA8_PACKET_SIZE] = {0};
    OTA_Packet_s * const otaPktPtr = (OTA_Packet_s *)TXdataBuffer;
    uint32_t ChannelsIn[16];
    TEST_ASSERT_EQUAL(sizeof(ChannelData), sizeof(ChannelsIn));

    fullres_fillChannelData();

    // Save the channels since they go into the same place
    memcpy(ChannelsIn, ChannelData, sizeof(ChannelData));
    OtaUpdateSerializers(smHybridOr16ch, OTA8_PACKET_SIZE);
    OtaSetFullResNextChannelSet(false);
    resetTestChannelData();

    // ** PACKET ONE **
    memset(TXdataBuffer, 0, sizeof(TXdataBuffer)); // must be zeroed before packing
    OtaPackChannelData(otaPktPtr, ChannelsIn, false);
    OtaUnpackChannelData(otaPktPtr, ChannelData);
    for (unsigned ch=0; ch<8; ++ch)
    {
        TEST_ASSERT_UINT_WITHIN(1, ChannelsIn[ch], ChannelData[ch]);
    }

    // ** PACKET TWO **
    memset(TXdataBuffer, 0, sizeof(TXdataBuffer)); // must be zeroed before packing
    OtaPackChannelData(otaPktPtr, ChannelsIn, false);
    OtaUnpackChannelData(otaPktPtr, ChannelData);
    for (unsigned ch=8; ch<16; ++ch)
    {
        TEST_ASSERT_UINT_WITHIN(1, ChannelsIn[ch], ChannelData[ch]);
    }
}

static void sendFullres(uint32_t const *channelsIn, uint8_t nonce)
{
    OTA_Packet_s pkt = {};
    OtaNonce = nonce;
    OtaPackChannelData(&pkt, channelsIn, false);
    OtaUnpackChannelData(&pkt, ChannelData);
}

// Every value is within 1 after one packet, and exact after both roundings
void test_fullres_everyValueHeldIsExact()
{
    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);
    for (uint32_t val = CRSF_CHANNEL_VALUE_EXT_MIN; val <= CRSF_CHANNEL_VALUE_EXT_MAX; ++val)
    {
        uint32_t channelsIn[CRSF_NUM_CHANNELS];
        for (auto &ch : channelsIn)
            ch = val;
        for (uint32_t const from : { CRSF_CHANNEL_VALUE_EXT_MIN, CRSF_CHANNEL_VALUE_EXT_MAX, CRSF_CHANNEL_VALUE_UNSET })
        {
            for (uint8_t const firstNonce : { 2, 3 }) // odd then even parity, and even then odd
            {
                for (auto &ch : ChannelData)
                    ch = from;
                sendFullres(channelsIn, firstNonce);
                for (unsigned ch = 0; ch < 8; ++ch)
                    TEST_ASSERT_UINT_WITHIN(1, val, ChannelData[ch]);
                sendFullres(channelsIn, firstNonce ^ 1);
                TEST_ASSERT_EQUAL_UINT32_ARRAY(channelsIn, ChannelData, 8);
            }
        }
    }
    // Over the max is limited to it
    uint32_t channelsIn[CRSF_NUM_CHANNELS];
    for (auto &ch : channelsIn)
        ch = CRSF_CHANNEL_VALUE_EXT_MAX + 1;
    sendFullres(channelsIn, 2);
    sendFullres(channelsIn, 3);
    TEST_ASSERT_EQUAL(CRSF_CHANNEL_VALUE_EXT_MAX, ChannelData[0]);
}

// Packets needed for all still channels to become exact in 8ch, 12ch and 16ch mode, from every starting nonce,
// at every TLM ratio, with and without every other packet being used for DataUl
void test_fullres_stillExactAllTlmRatios()
{
    uint32_t channelsIn[CRSF_NUM_CHANNELS];
    for (unsigned ch = 0; ch < CRSF_NUM_CHANNELS; ++ch)
        channelsIn[ch] = 991 + ch; // even and odd
    for (auto const mode : { smWideOr8ch, sm12ch, smHybridOr16ch })
    {
        OtaUpdateSerializers(mode, OTA8_PACKET_SIZE);
        unsigned const numChannels = (mode == smWideOr8ch) ? 8 : (mode == sm12ch) ? 12 : 16;
        for (unsigned tlm = 1; tlm <= 128; tlm *= 2)
        {
            for (unsigned dataUl = 0; dataUl <= 1; ++dataUl)
            {
                // 12ch and 16ch only have some of the channels in every other packet
                unsigned const maxPackets = (mode == smWideOr8ch) ? 4 : 2 * ((tlm == 4 && dataUl) ? 7 : 4);
                for (unsigned start = 0; start < 256; ++start)
                {
                    for (uint32_t const from : { CRSF_CHANNEL_VALUE_EXT_MIN, CRSF_CHANNEL_VALUE_EXT_MAX })
                    {
                        for (auto &ch : ChannelData)
                            ch = from;
                        bool isDataUl = true;
                        unsigned received = 0;
                        for (unsigned nonce = start; received < maxPackets; ++nonce)
                        {
                            if (tlm != 1 && nonce % tlm == 0)
                                continue;
                            isDataUl = dataUl && !isDataUl;
                            if (isDataUl)
                                continue;
                            sendFullres(channelsIn, nonce);
                            ++received;
                        }
                        for (unsigned ch = 0; ch < numChannels; ++ch)
                        {
                            if (ch != 13 || mode == smHybridOr16ch) // 8ch and 12ch have the arm status there
                                TEST_ASSERT_EQUAL(channelsIn[ch], ChannelData[ch]);
                        }
                    }
                }
            }
        }
    }
}

// Random movement with packet loss: never more than 1 off for the channels in the packet
void test_fullres_loss()
{
    uint32_t channelsIn[CRSF_NUM_CHANNELS] = {0};
    srand(3);
    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);
    for (uint32_t n = 0; n < 100000; ++n)
    {
        for (unsigned ch = 0; ch < 8; ++ch)
        {
            int const moved = (rand() % 50 == 0) ? rand() % 1985 : (int)channelsIn[ch] + rand() % 5 - 2;
            channelsIn[ch] = constrain(moved, CRSF_CHANNEL_VALUE_EXT_MIN, CRSF_CHANNEL_VALUE_EXT_MAX);
        }
        if (rand() % 10 < 7)
            continue;
        sendFullres(channelsIn, n);
        for (unsigned ch = 0; ch < 8; ++ch)
            TEST_ASSERT_UINT_WITHIN(1, channelsIn[ch], ChannelData[ch]);
    }
}

void test_decodingHybridWide_AUX1()
{
    // Switch 0 is 2 pos, also tests the uplink_TX_Power
    test_decodingHybridWide(7, 0, CRSF_CHANNEL_VALUE_1000);
    test_decodingHybridWide(7, 0, CRSF_CHANNEL_VALUE_2000);
}

void test_decodingHybridWide_AUXX_low()
{
    constexpr int N_SWITCHES = 8;
    for (int i=0; i<N_SWITCHES; ++i)
        test_decodingHybridWide(i, 0, CRSF_CHANNEL_VALUE_1000);
}

// Known-good packets for nonces 1 to 4, which send the low bit of channels 1, 2, 3, 0
void test_rrLsb_vectors()
{
    struct { uint32_t in[4]; uint8_t packed[4][5]; uint32_t out[4][4]; } const VECTORS[] = {
        { {172, 172, 172, 172},
          {{0x00, 0x00, 0x00, 0x00, 0x00}, {0x00, 0x00, 0x00, 0x00, 0x00}, {0x00, 0x00, 0x00, 0x00, 0x00}, {0x00, 0x00, 0x00, 0x00, 0x00}},
          {{171, 172, 171, 171}, {172, 172, 172, 172}, {172, 172, 172, 172}, {172, 172, 172, 172}} },
        { {1811, 1811, 1811, 1811},
          {{0xE9, 0xC8, 0x36, 0xB9, 0x37}, {0xE9, 0xA7, 0x44, 0xF8, 0x6D}, {0xE9, 0xC8, 0x36, 0xB6, 0x01}, {0xE9, 0xA7, 0x44, 0xFB, 0xA3}},
          {{1811, 1811, 1811, 1811}, {1811, 1811, 1811, 1811}, {1811, 1811, 1811, 1811}, {1811, 1811, 1811, 1811}} },
        { {992, 992, 992, 992},
          {{0x34, 0xE4, 0x20, 0x81, 0x18}, {0x34, 0xE4, 0x20, 0x81, 0x18}, {0x34, 0xE4, 0x20, 0x81, 0x18}, {0x34, 0xE4, 0x20, 0x81, 0x18}},
          {{991, 992, 991, 991}, {992, 992, 992, 992}, {992, 992, 992, 992}, {992, 992, 992, 992}} },
        { {173, 993, 1810, 524},
          {{0x80, 0x31, 0x7F, 0x28, 0x96}, {0x00, 0x10, 0x8D, 0x6B, 0x02}, {0x00, 0x31, 0x7F, 0x28, 0x96}, {0x80, 0x10, 0x8D, 0x6B, 0x02}},
          {{173, 993, 1809, 523}, {173, 993, 1810, 524}, {173, 993, 1810, 524}, {173, 993, 1810, 524}} },
    };

    OtaUpdateSerializers(smWideOr8ch, OTA4_PACKET_SIZE);
    for (auto const &v : VECTORS)
    {
        uint32_t channelsIn[CRSF_NUM_CHANNELS] = {0};
        memcpy(channelsIn, v.in, sizeof(v.in));
        memset(ChannelData, 0, sizeof(ChannelData)); // the vectors start from 0, not UNSET
        for (unsigned i = 0; i < 4; ++i)
        {
            OTA_Packet_s pkt = {};
            OtaNonce = i + 1;
            OtaPackChannelData(&pkt, channelsIn, false);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(v.packed[i], pkt.std.rc.ch.raw, 5);
            OtaUnpackChannelData(&pkt, ChannelData);
            TEST_ASSERT_EQUAL_UINT32_ARRAY(v.out[i], ChannelData, 4);
        }
    }
}

// Out of range channels are limited to 988us-2012us
void test_rrLsb_clamp()
{
    uint32_t channelsIn[CRSF_NUM_CHANNELS] = { CRSF_CHANNEL_VALUE_EXT_MIN, CRSF_CHANNEL_VALUE_STD_MIN, CRSF_CHANNEL_VALUE_STD_MAX, CRSF_CHANNEL_VALUE_EXT_MAX };
    OtaUpdateSerializers(smWideOr8ch, OTA4_PACKET_SIZE);
    for (uint8_t nonce = 1; nonce <= 4; ++nonce)
    {
        OTA_Packet_s pkt = {};
        OtaNonce = nonce;
        OtaPackChannelData(&pkt, channelsIn, false);
        OtaUnpackChannelData(&pkt, ChannelData);
    }
    uint32_t const expected[4] = { CRSF_CHANNEL_VALUE_STD_MIN, CRSF_CHANNEL_VALUE_STD_MIN, CRSF_CHANNEL_VALUE_STD_MAX, CRSF_CHANNEL_VALUE_STD_MAX };
    TEST_ASSERT_EQUAL_UINT32_ARRAY(expected, ChannelData, 4);
}

// Random movement with packet loss: never more than 1 off, never overshoots
void test_rrLsb_loss()
{
    uint32_t channelsIn[CRSF_NUM_CHANNELS] = {0};
    uint32_t prev[4];
    bool first = true;
    srand(1);
    OtaUpdateSerializers(smWideOr8ch, OTA4_PACKET_SIZE);
    for (uint32_t n = 0; n < 200000; ++n)
    {
        for (unsigned ch = 0; ch < 4; ++ch)
        {
            if (n == 0 || rand() % 50 == 0)
                channelsIn[ch] = CRSF_CHANNEL_VALUE_STD_MIN + rand() % 1640;
            else
            {
                int const moved = (int)channelsIn[ch] + rand() % 5 - 2;
                channelsIn[ch] = constrain(moved, CRSF_CHANNEL_VALUE_STD_MIN, CRSF_CHANNEL_VALUE_STD_MAX);
            }
        }
        if (rand() % 10 < 7)
            continue;
        OTA_Packet_s pkt = {};
        OtaNonce = n;
        OtaPackChannelData(&pkt, channelsIn, false);
        OtaUnpackChannelData(&pkt, ChannelData);
        for (unsigned ch = 0; ch < 4; ++ch)
        {
            TEST_ASSERT_UINT_WITHIN(1, channelsIn[ch], ChannelData[ch]);
            if (!first)
            {
                TEST_ASSERT_TRUE(ChannelData[ch] >= std::min(prev[ch], channelsIn[ch]));
                TEST_ASSERT_TRUE(ChannelData[ch] <= std::max(prev[ch], channelsIn[ch]));
            }
            prev[ch] = ChannelData[ch];
        }
        first = false;
    }
}

// Received packets needed for a still stick to become exact on all channels, from every starting nonce,
// with and without every other packet being used for DataUl
void test_rrLsb_stillExactAllTlmRatios()
{
    struct { unsigned tlm; unsigned maxPackets; unsigned maxPacketsDataUl; } const LIMITS[] = {
        { 1, 2, 3 }, { 2, 3, 3 }, { 4, 3, 4 }, { 8, 3, 5 }, { 16, 3, 5 }, { 32, 3, 5 }, { 64, 3, 5 }, { 128, 3, 5 }
    };
    OtaUpdateSerializers(smWideOr8ch, OTA4_PACKET_SIZE);
    for (auto const &limit : LIMITS)
    {
        for (unsigned dataUl = 0; dataUl <= 1; ++dataUl)
        {
            for (unsigned start = 0; start < 256; ++start)
            {
                for (uint32_t const val : { 991, 992 }) // even and odd distance from 988us
                {
                    for (uint32_t const from : { CRSF_CHANNEL_VALUE_STD_MIN, CRSF_CHANNEL_VALUE_STD_MAX })
                    {
                        uint32_t const channelsIn[CRSF_NUM_CHANNELS] = { val, val, val, val };
                        for (unsigned ch = 0; ch < 4; ++ch)
                            ChannelData[ch] = from;
                        bool isDataUl = true;
                        unsigned received = 0;
                        for (unsigned nonce = start; received < (dataUl ? limit.maxPacketsDataUl : limit.maxPackets); ++nonce)
                        {
                            if (limit.tlm != 1 && nonce % limit.tlm == 0)
                                continue;
                            isDataUl = dataUl && !isDataUl;
                            if (isDataUl)
                                continue;
                            OTA_Packet_s pkt = {};
                            OtaNonce = nonce;
                            OtaPackChannelData(&pkt, channelsIn, false);
                            OtaUnpackChannelData(&pkt, ChannelData);
                            ++received;
                        }
                        TEST_ASSERT_EQUAL_UINT32_ARRAY(channelsIn, ChannelData, 4);
                    }
                }
            }
        }
    }
}

// Every value must become exact after 2 consecutive packets, no matter which side it was approached from
void test_rrLsb_everyValueHeldIsExact()
{
    for (auto const mode : { smWideOr8ch, smHybridOr16ch })
    {
        OtaUpdateSerializers(mode, OTA4_PACKET_SIZE);
        for (uint32_t const from : { CRSF_CHANNEL_VALUE_STD_MIN, CRSF_CHANNEL_VALUE_STD_MAX })
        {
            for (uint32_t val = CRSF_CHANNEL_VALUE_STD_MIN; val <= CRSF_CHANNEL_VALUE_STD_MAX; ++val)
            {
                uint32_t const channelsIn[CRSF_NUM_CHANNELS] = { val, val, val, val };
                for (unsigned start = 0; start < 8; ++start)
                {
                    for (unsigned ch = 0; ch < 4; ++ch)
                        ChannelData[ch] = from;
                    for (unsigned nonce = start; nonce < start + 2; ++nonce)
                    {
                        OTA_Packet_s pkt = {};
                        OtaNonce = nonce;
                        OtaPackChannelData(&pkt, channelsIn, false);
                        OtaUnpackChannelData(&pkt, ChannelData);
                    }
                    TEST_ASSERT_EQUAL_UINT32_ARRAY(channelsIn, ChannelData, 4);
                }
            }
        }
    }
}

// DVDA sends the same channels on nonces N*n+1 to N*n+N, so if 2 consecutive packets arrive the update is
// exact, even when moving. A 2x group with telemetry only has 1 packet, which is still never more than 1 off
static void testRrLsbDvda(unsigned const numOfSends)
{
    constexpr unsigned TLM = 128;
    uint32_t channelsIn[CRSF_NUM_CHANNELS] = {0};
    srand(2);
    OtaUpdateSerializers(smWideOr8ch, OTA4_PACKET_SIZE);
    for (unsigned group = 0; group < 6400; ++group)
    {
        for (unsigned ch = 0; ch < 4; ++ch)
            channelsIn[ch] = CRSF_CHANNEL_VALUE_STD_MIN + rand() % 1640;
        unsigned received = 0;
        for (unsigned nonce = group * numOfSends + 1; nonce <= (group + 1) * numOfSends; ++nonce)
        {
            if (nonce % TLM == 0)
                continue;
            OTA_Packet_s pkt = {};
            OtaNonce = nonce;
            OtaPackChannelData(&pkt, channelsIn, false);
            OtaUnpackChannelData(&pkt, ChannelData);
            ++received;
        }
        for (unsigned ch = 0; ch < 4; ++ch)
            TEST_ASSERT_UINT_WITHIN(received >= 2 ? 0 : 1, channelsIn[ch], ChannelData[ch]);
    }
}

void test_rrLsb_dvda2x() { testRrLsbDvda(2); }
void test_rrLsb_dvda4x() { testRrLsbDvda(4); }

// Airport packets carry a 6 bit (std) / 5 bit (full res) byte count, which can exceed the payload size
static void test_unpackAirportCount(const uint8_t packetSize, const uint8_t maxPayload, const uint8_t maxCount)
{
    OtaUpdateSerializers(smWideOr8ch, packetSize);
    for (uint8_t count = 0; count <= maxCount; count++)
    {
        // exactly sized packet so ASan catches reads past it
        auto *raw = new uint8_t[packetSize]();
        auto *otaPkt = (OTA_Packet_s *)raw;
        otaPkt->std.type = PACKET_TYPE_DATA;
        if (packetSize == OTA8_PACKET_SIZE)
            otaPkt->full.airport.count = count;
        else
            otaPkt->std.airport.count = count;

        FIFO<AP_MAX_BUF_LEN> out;
        OtaUnpackAirportData(otaPkt, &out);
        delete[] raw;
        TEST_ASSERT_EQUAL_UINT16(std::min(count, maxPayload), out.size());
    }
}

void test_unpackAirportData_std_countBeyondPayload()
{
    test_unpackAirportCount(OTA4_PACKET_SIZE, ELRS4_DATA_DL_BYTES_PER_CALL, 63);
}

void test_unpackAirportData_full_countBeyondPayload()
{
    test_unpackAirportCount(OTA8_PACKET_SIZE, ELRS8_DATA_DL_BYTES_PER_CALL, 31);
}

// Unity setup/teardown
void setUp() {}
void tearDown() {}

int main(int argc, char **argv)
{
    UNITY_BEGIN();
    RUN_TEST(test_crsf_endpoints);
    RUN_TEST(test_crsfToBit);
    RUN_TEST(test_bitToCrsf);
    RUN_TEST(test_crsfToN);
    RUN_TEST(test_nToCrsf);

    RUN_TEST(test_encodingHybrid8_3);
    RUN_TEST(test_encodingHybrid8_7);
    RUN_TEST(test_decodingHybrid8_all);
    RUN_TEST(test_channelDataComplete_hybrid8);
    RUN_TEST(test_channelDataComplete_wide8ch);
    RUN_TEST(test_channelDataComplete_12ch);
    RUN_TEST(test_channelDataComplete_16ch);
    RUN_TEST(test_channelInCurrentMode);
    RUN_TEST(test_channelInCurrentMode_12chFromOldTx);

    RUN_TEST(test_encodingHybridWide_low);
    RUN_TEST(test_decodingHybridWide_AUX1);
    RUN_TEST(test_decodingHybridWide_AUXX_low);

    RUN_TEST(test_rrLsb_vectors);
    RUN_TEST(test_rrLsb_clamp);
    RUN_TEST(test_rrLsb_loss);
    RUN_TEST(test_rrLsb_stillExactAllTlmRatios);
    RUN_TEST(test_rrLsb_everyValueHeldIsExact);
    RUN_TEST(test_rrLsb_dvda2x);
    RUN_TEST(test_rrLsb_dvda4x);

    RUN_TEST(test_encodingFullresPowerLevels);
    RUN_TEST(test_encodingFullres8ch);
    RUN_TEST(test_encodingFullres16ch);
    RUN_TEST(test_encodingFullres12ch);
    RUN_TEST(test_decodingFullres16chLow);
    RUN_TEST(test_fullres_everyValueHeldIsExact);
    RUN_TEST(test_fullres_stillExactAllTlmRatios);
    RUN_TEST(test_fullres_loss);

    RUN_TEST(test_unpackAirportData_std_countBeyondPayload);
    RUN_TEST(test_unpackAirportData_full_countBeyondPayload);

    UNITY_END();

    return 0;
}

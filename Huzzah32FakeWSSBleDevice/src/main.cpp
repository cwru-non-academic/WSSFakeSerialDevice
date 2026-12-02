#include <Arduino.h>
#include <NimBLEDevice.h>

#include <algorithm>
#include <nimble/porting/nimble/include/nimble/nimble_port.h>

#include "WssSimulator.h"

namespace
{
constexpr char DeviceName[] = "WSS";
constexpr char ServiceUuid[] = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
constexpr char RxUuid[] = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
constexpr char TxUuid[] = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";
constexpr uint16_t PreferredMtu = 247;
constexpr size_t AttNotificationOverhead = 3;
constexpr size_t DefaultNotificationBytes = 20;
// Enough for the replies to a complete 512-byte characteristic write, even if
// it contains only short module queries that produce longer replies.
constexpr size_t ReplyBufferBytes = 4096;

// After advertising starts, the BLE host task owns the connection, parser, and reply queue.
NimBLEServer* server;
NimBLECharacteristic* tx;
uint16_t connection = BLE_HS_CONN_HANDLE_NONE;
bool subscribed = false;
ble_npl_callout replyEvent;
std::array<uint8_t, ReplyBufferBytes> replyBytes;
size_t replyHead = 0;
size_t replySize = 0;

void scheduleReplies(uint32_t delayMs)
{
    const auto ticks = ble_npl_time_ms_to_ticks32(delayMs);
    ble_npl_callout_reset(&replyEvent, std::max<ble_npl_time_t>(1, ticks));
}

void clearReplies()
{
    ble_npl_callout_stop(&replyEvent);
    replyHead = 0;
    replySize = 0;
}

void queueReply(const uint8_t* bytes, size_t size)
{
    if (!subscribed)
        return;
    if (size > replyBytes.size() - replySize)
    {
        Serial.println("WSS reply queue full");
        return;
    }

    const size_t tail = (replyHead + replySize) % replyBytes.size();
    const size_t firstPart = std::min(size, replyBytes.size() - tail);
    std::copy_n(bytes, firstPart, replyBytes.data() + tail);
    std::copy_n(bytes + firstPart, size - firstPart, replyBytes.data());
    const bool wasEmpty = replySize == 0;
    replySize += size;
    if (wasEmpty)
        scheduleReplies(1);
}

void sendReplies(ble_npl_event*)
{
    if (!subscribed || replySize == 0)
        return;

    const size_t mtu = server->getPeerMTU(connection);
    const size_t maxChunk = mtu > AttNotificationOverhead
                                ? mtu - AttNotificationOverhead
                                : DefaultNotificationBytes;
    while (replySize != 0)
    {
        const size_t chunk = std::min({maxChunk, replySize, replyBytes.size() - replyHead});
        if (!tx->notify(replyBytes.data() + replyHead, chunk, connection))
        {
            // Retry the same bytes if the stack has no room for another notification yet.
            scheduleReplies(10);
            return;
        }
        replyHead = (replyHead + chunk) % replyBytes.size();
        replySize -= chunk;
    }
}

void writeLed(bool on)
{
    digitalWrite(LED_BUILTIN, on ? HIGH : LOW);
}

uint8_t randomByte()
{
    return static_cast<uint8_t>(esp_random());
}

WssSimulator simulator(queueReply, writeLed, randomByte);

class ServerCallbacks : public NimBLEServerCallbacks
{
    void onConnect(NimBLEServer*, NimBLEConnInfo& peer) override
    {
        connection = peer.getConnHandle();
    }

    void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int) override
    {
        subscribed = false;
        connection = BLE_HS_CONN_HANDLE_NONE;
        clearReplies();
        simulator.reset();
    }
} serverCallbacks;

class RxCallbacks : public NimBLECharacteristicCallbacks
{
    void onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo& peer) override
    {
        if (peer.getConnHandle() == connection)
        {
            const auto bytes = characteristic->getValue();
            simulator.receive(bytes.data(), bytes.size());
        }
    }
} rxCallbacks;

class TxCallbacks : public NimBLECharacteristicCallbacks
{
    void onSubscribe(NimBLECharacteristic*, NimBLEConnInfo& peer, uint16_t value) override
    {
        if (peer.getConnHandle() == connection)
        {
            subscribed = (value & 1) != 0;
            if (!subscribed)
                clearReplies();
        }
    }
} txCallbacks;
}

void setup()
{
    Serial.begin(115200);
    pinMode(LED_BUILTIN, OUTPUT);
    writeLed(false);

    if (!NimBLEDevice::init(DeviceName))
    {
        Serial.println("Could not initialize BLE");
        return;
    }
    NimBLEDevice::setMTU(PreferredMtu);
    ble_npl_callout_init(&replyEvent, nimble_port_get_dflt_eventq(), sendReplies, nullptr);

    server = NimBLEDevice::createServer();
    server->setCallbacks(&serverCallbacks, false);
    server->advertiseOnDisconnect(true);
    auto* service = server->createService(ServiceUuid);
    auto* rx = service->createCharacteristic(RxUuid, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    rx->setCallbacks(&rxCallbacks);
    tx = service->createCharacteristic(TxUuid, NIMBLE_PROPERTY::NOTIFY);
    tx->setCallbacks(&txCallbacks);
    if (!service->start())
    {
        Serial.println("Could not register WSS service");
        return;
    }

    NimBLEAdvertisementData advertisement;
    auto* advertising = NimBLEDevice::getAdvertising();
    if (!advertisement.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP) ||
        !advertisement.setCompleteServices(NimBLEUUID(ServiceUuid)) ||
        !advertisement.setName(DeviceName) ||
        !advertising->setAdvertisementData(advertisement) ||
        !advertising->start())
    {
        Serial.println("Could not advertise WSS");
    }
}

void loop()
{
    delay(100);
}

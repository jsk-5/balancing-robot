#include <TuningTransport.h>
#include <BluetoothSerial.h>
#include <string.h>
#include <esp_heap_caps.h>

#if !defined(CONFIG_BT_SPP_ENABLED)
#error "Bluetooth Classic SPP requires the original ESP32 and an SPP-enabled framework"
#endif

TuningTransport tuningTransport;

bool TuningTransport::begin()
{
    commands = xQueueCreate(8, sizeof(TuningCommand));
    serialOutput = xQueueCreate(12, sizeof(Output));
    wirelessOutput = xQueueCreate(12, sizeof(Output));
    wirelessInput = xQueueCreate(8, sizeof(Received));
    if (!commands || !serialOutput || !wirelessOutput || !wirelessInput) return false;
    if (xTaskCreatePinnedToCore(taskEntry, "tuning_io", 6144, this, 1, nullptr, 0) != pdPASS) return false;
    // setup() must not reserve capture memory while Bluedroid is initializing.
    uint32_t startedMs = millis();
    while (!startupComplete.load())
    {
        if (millis() - startedMs >= 15000) return false;
        delay(1);
    }
    return bluetoothState.load() == 1;
}

void TuningTransport::taskEntry(void *context)
{
    static_cast<TuningTransport *>(context)->run();
}

bool TuningTransport::send(const char *line, uint32_t session)
{
    Output output{};
    output.session = session;
    strlcpy(output.line, line, sizeof(output.line));
    return xQueueSend(session ? wirelessOutput : serialOutput, &output, 0) == pdTRUE;
}

bool TuningTransport::broadcast(const char *line)
{
    bool sent = send(line, 0);
    uint32_t session = lease.current();
    if (session) sent = send(line, session) && sent;
    return sent;
}

bool TuningTransport::next(TuningCommand &command)
{
    return xQueueReceive(commands, &command, 0) == pdTRUE;
}

bool TuningTransport::valid(const TuningCommand &command, uint32_t nowMs) const
{
    return tuning::commandFresh(command.generation, stopGeneration.load(), command.receivedMs, nowMs)
           && (command.session == 0 || lease.fresh(command.session, nowMs));
}

void TuningTransport::receive(tuning::LineParser &parser, char character, uint32_t session)
{
    bool invalid = parser.overflow && (character == '\r' || character == '\n');
    if (!parser.push(character))
    {
        if (invalid) send("# ERROR: command too long or invalid characters\n", session);
        return;
    }
    // Heartbeats bypass command/download queues and never generate output.
    if (session && strcmp(parser.line, "ping") == 0)
    {
        lease.heartbeat(millis());
        return;
    }
    TuningCommand command{};
    command.session = session;
    command.receivedMs = millis();
    strlcpy(command.line, parser.line, sizeof(command.line));
    // Emergency stop bypasses a full command queue and revokes older commands.
    char verb[80];
    strlcpy(verb, parser.line, sizeof(verb));
    char *saved = nullptr;
    char *first = strtok_r(verb, " \t", &saved);
    if (first && strcmp(first, "stop") == 0 && !strtok_r(nullptr, " \t", &saved))
    {
        stopGeneration.fetch_add(1);
        stopRequested.store(true);
        return;
    }
    command.generation = stopGeneration.load();
    if (xQueueSend(commands, &command, 0) != pdTRUE)
        send("# ERROR: command queue full; retry\n", session);
}

// Callbacks only update link state or copy bounded packets into a queue. They
// never touch sensors, motor state, gains or the capture buffer.
void TuningTransport::sppCallback(esp_spp_cb_event_t event, esp_spp_cb_param_t *parameter)
{
    auto &transport = tuningTransport;
    uint32_t handle = transport.connectionHandle.load();
    if (event == ESP_SPP_START_EVT)
        transport.sppReady.store(parameter->start.status == ESP_SPP_SUCCESS);
    else if (event == ESP_SPP_SRV_STOP_EVT)
        transport.sppReady.store(false);
    else if (event == ESP_SPP_SRV_OPEN_EVT && parameter->srv_open.status == ESP_SPP_SUCCESS && !handle)
    {
        transport.connectionHandle.store(parameter->srv_open.handle);
        transport.congested.store(false);
        transport.writeResult.store(0);
        uint32_t session = transport.sessionCounter.fetch_add(1) + 1;
        if (!session) session = transport.sessionCounter.fetch_add(1) + 1;
        transport.lease.connect(session, millis());
    }
    else if (event == ESP_SPP_CLOSE_EVT && parameter->close.handle == handle)
    {
        transport.lease.disconnect();
        transport.connectionHandle.store(0);
    }
    else if (event == ESP_SPP_CONG_EVT && parameter->cong.handle == handle)
        transport.congested.store(parameter->cong.cong);
    else if (event == ESP_SPP_WRITE_EVT && parameter->write.handle == handle)
    {
        transport.congested.store(parameter->write.cong);
        transport.writeResult.store(parameter->write.status == ESP_SPP_SUCCESS ? parameter->write.len : -1);
    }
    else if (event == ESP_SPP_DATA_IND_EVT && parameter->data_ind.handle == handle)
    {
        Received packet{};
        packet.session = transport.lease.current();
        if (!packet.session) return;
        if (parameter->data_ind.len <= sizeof(packet.bytes))
        {
            packet.length = parameter->data_ind.len;
            memcpy(packet.bytes, parameter->data_ind.data, packet.length);
            if (xQueueSend(transport.wirelessInput, &packet, 0) == pdTRUE) return;
        }
        // Never parse a stream with dropped bytes; revoke it and fail closed.
        transport.lease.disconnect();
        esp_spp_disconnect(handle);
    }
}

void TuningTransport::run()
{
    BluetoothSerial bluetooth;
    bluetooth.enableSSP(false, false);
    // Route RX through our session-tagged queue rather than the library's
    // byte queue, which can silently drop bytes and mix disconnected sessions.
    bluetooth.onData([](const uint8_t *, size_t) {});
    bluetooth.register_callback(sppCallback);
    tuning::LineParser serialParser, wirelessParser;
    uint32_t activeSession = 0;
    Output serialPending{}, wirelessPending{};
    bool haveSerial = false, haveWireless = false, awaitingWrite = false;
    size_t serialOffset = 0;
    uint32_t wirelessProgressMs = 0;
    bool radioOn = false;
    for (;;)
    {
        if (bluetoothRequested.load() != radioOn)
        {
            if (bluetoothRequested.load())
            {
                if (!startupComplete.load())
                    Serial.printf("# Starting Bluetooth; internal heap free=%lu largest=%lu bytes\n",
                                  static_cast<unsigned long>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                                  static_cast<unsigned long>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
                sppReady.store(false);
                radioOn = bluetooth.begin("BalanceRobot", false, true);
                uint32_t startedMs = millis();
                while (radioOn && !sppReady.load() && millis() - startedMs < 5000) delay(1);
                radioOn = radioOn && sppReady.load();
                if (!radioOn) bluetooth.end();
                bluetoothState.store(radioOn ? 1 : -1);
                if (!radioOn) bluetoothRequested.store(false);
                if (radioOn)
                {
                    char announcement[160];
                    snprintf(announcement, sizeof(announcement),
                             "# Bluetooth ready: pair with BalanceRobot (%s), Classic SPP\n",
                             bluetooth.getBtAddressString().c_str());
                    send(announcement, 0);
                }
                else send("# ERROR: Bluetooth startup failed; control startup disabled\n", 0);
            }
            else
            {
                lease.disconnect();
                bluetooth.end();
                connectionHandle.store(0);
                radioOn = false;
                bluetoothState.store(0);
            }
        }
        startupComplete.store(true);
        uint32_t session = lease.current();
        if (session && !lease.fresh(session, millis()))
        {
            lease.disconnect();
            esp_spp_disconnect(connectionHandle.load());
            session = 0;
        }
        if (session != activeSession)
        {
            activeSession = session;
            wirelessParser = {};
            haveWireless = awaitingWrite = false;
            if (session) send("# BLUETOOTH_READY heartbeat_ms=400 timeout_ms=1500\n", session);
        }
        // Bound input work on both transports, including under a command flood.
        for (int count = 0; count < 64 && Serial.available(); count++)
            receive(serialParser, Serial.read(), 0);
        Received packet;
        if (xQueueReceive(wirelessInput, &packet, 0) == pdTRUE && packet.session == activeSession && activeSession)
        {
            for (size_t index = 0; index < packet.length; index++)
                receive(wirelessParser, packet.bytes[index], activeSession);
        }
        if (!haveSerial && xQueueReceive(serialOutput, &serialPending, 0) == pdTRUE)
        {
            haveSerial = true;
            serialOffset = 0;
        }
        if (haveSerial)
        {
            size_t remaining = strlen(serialPending.line) - serialOffset;
            size_t capacity = Serial.availableForWrite();
            size_t count = remaining < capacity ? remaining : capacity;
            if (count) serialOffset += Serial.write(reinterpret_cast<const uint8_t *>(serialPending.line) + serialOffset, count);
            if (serialOffset == strlen(serialPending.line)) haveSerial = false;
        }
        if (!haveWireless && xQueueReceive(wirelessOutput, &wirelessPending, 0) == pdTRUE)
        {
            haveWireless = true;
            awaitingWrite = false;
            wirelessProgressMs = millis();
        }
        if (haveWireless)
        {
            if (!activeSession || wirelessPending.session != activeSession) haveWireless = false;
            else
            {
                int result = writeResult.load();
                bool failed = false;
                if (awaitingWrite && result)
                {
                    failed = result != static_cast<int>(strlen(wirelessPending.line));
                    haveWireless = false;
                    awaitingWrite = false;
                }
                else if (!awaitingWrite && !congested.load())
                {
                    writeResult.store(0);
                    awaitingWrite = true;
                    // Asynchronous SPP write: wait for WRITE/CONG events before
                    // another packet. No blocking BluetoothSerial::write/flush.
                    failed = esp_spp_write(connectionHandle.load(), strlen(wirelessPending.line),
                                           reinterpret_cast<uint8_t *>(wirelessPending.line)) != ESP_OK;
                }
                if (failed || millis() - wirelessProgressMs > 2000)
                {
                    lease.disconnect();
                    esp_spp_disconnect(connectionHandle.load());
                    haveWireless = awaitingWrite = false;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

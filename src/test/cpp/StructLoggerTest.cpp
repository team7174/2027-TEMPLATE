#include <stdexcept>
#include <string>

#include <catch2/catch_test_macros.hpp>

#include "chargerlib/core/GyroIO.hpp"
#include "chargerlib/core/MotorIO.hpp"
#include "chargerlib/core/StructLogger.hpp"
#include "wpi/datalog/DataLogReader.hpp"
#include "wpi/datalog/DataLogWriter.hpp"
#include "wpi/util/MemoryBuffer.hpp"
#include "wpi/util/raw_ostream.hpp"

using namespace wpi::units::literals;

struct StructLoggerTestValue {
    bool enabled = false;
};

template <>
struct wpi::util::Struct<StructLoggerTestValue> {
    static constexpr std::string_view GetTypeName() { return "StructLoggerTestValue"; }
    static constexpr size_t GetSize() { return 1; }
    static constexpr std::string_view GetSchema() { return "bool enabled"; }
    static void Pack(std::span<uint8_t> bytes, const StructLoggerTestValue& value) {
        wpi::util::PackStruct(bytes, value.enabled);
    }
    static StructLoggerTestValue Unpack(std::span<const uint8_t> bytes) {
        return {wpi::util::UnpackStruct<bool>(bytes)};
    }
};

namespace {
struct LocalTables {
    wpi::nt::NetworkTableInstance instance = wpi::nt::NetworkTableInstance::Create();
    ~LocalTables() { wpi::nt::NetworkTableInstance::Destroy(instance); }
};
}  // namespace

TEST_CASE("StructLogger publishes typed values and appends decodable WPILOG records", "[chargerlib][struct]") {
    LocalTables tables;
    constexpr auto motorPath = "/Test/Motor";
    auto topic = tables.instance.GetStructTopic<chargerlib::MotorInputs>(motorPath);
    auto subscriber = topic.Subscribe({});
    auto gyro = tables.instance.GetStructTopic<chargerlib::GyroInputs>("/Test/Gyro").Subscribe({});
    auto custom = tables.instance.GetStructTopic<StructLoggerTestValue>("/Test/Custom").Subscribe({});
    const chargerlib::MotorInputs expected{1_tr, 2_tps, 3_V, 4_A, wpi::units::celsius_t{25}, true};
    auto checkMotor = [&](const chargerlib::MotorInputs& value) {
        CHECK(value.position == expected.position);
        CHECK(value.velocity == expected.velocity);
        CHECK(value.appliedVoltage == expected.appliedVoltage);
        CHECK(value.currentDraw == expected.currentDraw);
        CHECK(value.temperature == expected.temperature);
        CHECK(value.connected);
    };
    std::string bytes;
    {
        wpi::log::DataLogWriter writer{std::make_unique<wpi::util::raw_string_ostream>(bytes)};
        {
            chargerlib::StructLogger<chargerlib::MotorInputs> logger{motorPath, writer, tables.instance};
            chargerlib::StructLogger<chargerlib::GyroInputs> gyroLogger{"/Test/Gyro", writer, tables.instance};
            chargerlib::StructLogger<StructLoggerTestValue> customLogger{"/Test/Custom", writer, tables.instance};
            logger.Log(expected);
            logger.Log(expected);
            gyroLogger.Log({.yaw = -2_tr});
            customLogger.Log({true});
            checkMotor(subscriber.Get());
            CHECK(gyro.Get().yaw == -2_tr);
            CHECK(custom.Get().enabled);
            CHECK(topic.Exists());
        }
        CHECK_FALSE(topic.Exists());
        CHECK_THROWS_AS((chargerlib::StructLogger<bool>{"/Invalid//Path", writer, tables.instance}),
                        std::invalid_argument);
        writer.Flush();
    }
    const std::span rawBytes{reinterpret_cast<const uint8_t*>(bytes.data()), bytes.size()};
    wpi::log::DataLogReader reader{wpi::util::MemoryBuffer::GetMemBufferCopy(rawBytes)};
    REQUIRE(reader.IsValid());
    int motorId = -1;
    int samples = 0;
    bool sawSchema = false;
    for (const auto& record : reader) {
        wpi::log::StartRecordData start;
        if (record.GetStartData(&start)) {
            if (start.name == motorPath) {
                motorId = start.entry;
                CHECK(start.type == "struct:ChargerLibMotorInputsV2");
            }
            if (start.name == "/.schema/struct:ChargerLibMotorInputsV2") {
                sawSchema = true;
            }
        } else if (record.GetEntry() == motorId) {
            REQUIRE(record.GetRaw().size() == 41);
            checkMotor(wpi::util::UnpackStruct<chargerlib::MotorInputs>(record.GetRaw()));
            ++samples;
        }
    }
    CHECK(sawSchema);
    CHECK(samples == 2);
}
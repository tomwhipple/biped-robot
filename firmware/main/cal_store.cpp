#include "cal_store.h"

#include <stddef.h>
#include <string.h>

#include "asbuilt_cal.h"

#ifdef ESP_PLATFORM
#include "nvs.h"
#include "nvs_flash.h"
#endif

namespace robot {
#ifdef ESP_PLATFORM
namespace {
constexpr const char* kNs = "bimo";
constexpr const char* kKey = "cal";
constexpr const char* kImuKey = "imucal";
}  // namespace
#endif

uint32_t calCrc32(const void* data, size_t len) {
    // Bitwise CRC-32 (IEEE, reflected). No table: this runs twice per boot at
    // most, and a 1 KB table is not worth the .rodata in a no-heap firmware.
    const uint8_t* p = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc >> 1) ^ (0xEDB88320u & (~(crc & 1u) + 1u));
        }
    }
    return ~crc;
}

void calPack(const obs::Calibration& cal, CalBlob& out) {
    memset(&out, 0, sizeof out);
    out.magic = kCalMagic;
    out.version = kCalVersion;
    out.joints = static_cast<uint16_t>(obs::kNumBusJoints);
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        out.zero_steps[b] = cal.zero_steps[b];
        out.dir[b] = cal.dir[b];
        out.fitted[b] = cal.fitted[b] ? 1 : 0;
        out.servo_id[b] = obs::kBusServoId[b];
    }
    out.crc = calCrc32(&out, sizeof out - sizeof out.crc);
}

void calUnfitArms(obs::Calibration& cal) {
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (isArmBusJoint(b)) cal.fitted[b] = 0;
    }
}

namespace {
bool unpackBus(const CalBlob& blob, uint16_t version, obs::Calibration& out) {
    if (blob.magic != kCalMagic) return false;
    if (blob.version != version) return false;
    if (blob.joints != static_cast<uint16_t>(obs::kNumBusJoints)) return false;
    if (blob.crc != calCrc32(&blob, sizeof blob - sizeof blob.crc)) return false;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        // Reject implausible values rather than trusting a blob that passed
        // CRC but was written by a build with a different convention.
        if (blob.zero_steps[b] < 0 || blob.zero_steps[b] > 4095) return false;
        if (blob.dir[b] != 1 && blob.dir[b] != -1) return false;
        if (blob.fitted[b] > 1) return false;
        // The map the calibration was measured under must be THIS build's
        // map -- a blob under a different bus map pairs zeros with the wrong
        // physical servos (see the note in cal_store.h).
        if (blob.servo_id[b] != obs::kBusServoId[b]) return false;
    }
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        out.zero_steps[b] = blob.zero_steps[b];
        out.dir[b] = blob.dir[b];
        out.fitted[b] = blob.fitted[b];
    }
    return true;
}
}  // namespace

bool calUnpack(const CalBlob& blob, obs::Calibration& out) {
    return unpackBus(blob, kCalVersion, out);
}

bool calUnpackV3(const CalBlob& blob, obs::Calibration& out) {
    obs::Calibration c;
    if (!unpackBus(blob, 3, c)) return false;
    calUnfitArms(c);       // their rows are in the arms' home frame (#368)
    out = c;
    return true;
}

namespace {
// A prototype-era calibration (v1/v2 values in kLegacyServoId order) as a v3
// calibration: each value lands on its joint's bus index (by name,
// kLegacyJointNames), those ten are fitted, and every other bus joint is
// absent at its defaults.
bool legacyToBus(const int32_t* zero, const int8_t* dir,
                 obs::Calibration& out) {
    obs::Calibration c;
    for (int b = 0; b < obs::kNumBusJoints; ++b) c.fitted[b] = 0;
    for (int i = 0; i < kLegacyJoints; ++i) {
        if (zero[i] < 0 || zero[i] > 4095) return false;
        if (dir[i] != 1 && dir[i] != -1) return false;
        const int b = obs::busIndexOfName(kLegacyJointNames[i]);
        if (b < 0) return false;
        c.zero_steps[b] = zero[i];
        c.dir[b] = dir[i];
        c.fitted[b] = 1;
    }
    out = c;
    return true;
}
}  // namespace

bool calUnpackV2(const CalBlobV2& blob, obs::Calibration& out) {
    if (blob.magic != kCalMagic) return false;
    if (blob.version != 2) return false;
    if (blob.joints != static_cast<uint16_t>(kLegacyJoints)) return false;
    if (blob.crc != calCrc32(&blob, sizeof blob - sizeof blob.crc)) return false;
    // v2 proves its map: only a blob measured under the prototype's map is
    // the prototype's calibration.
    for (int i = 0; i < kLegacyJoints; ++i) {
        if (blob.servo_id[i] != kLegacyServoId[i]) return false;
    }
    return legacyToBus(blob.zero_steps, blob.dir, out);
}

bool calUnpackV1(const CalBlobV1& blob, obs::Calibration& out) {
    if (blob.magic != kCalMagic) return false;
    if (blob.version != 1) return false;
    if (blob.joints != static_cast<uint16_t>(kLegacyJoints)) return false;
    if (blob.crc != calCrc32(&blob, sizeof blob - sizeof blob.crc)) {
        return false;
    }
    return legacyToBus(blob.zero_steps, blob.dir, out);
}

bool calIsAsBuilt(const obs::Calibration& cal) {
    for (int i = 0; i < kLegacyJoints; ++i) {
        const int b = obs::busIndexOfName(kLegacyJointNames[i]);
        if (b < 0 || !cal.fitted[b]) return false;
        if (cal.zero_steps[b] != kAsBuiltZeroSteps[i]) return false;
        if (cal.dir[b] != kAsBuiltDir[i]) return false;
    }
    return true;
}

#ifdef ESP_PLATFORM

bool calMigrateV1(obs::Calibration& out) {
    obs::Calibration v1;
    if (!calLoadV1(v1)) return false;
    if (!calIsAsBuilt(v1)) return false;   // unknown v1 values: recalibrate
    out = v1;
    return calSave(out);                   // re-persist as v4, map-bound
}

bool calMigrateV3(obs::Calibration& out) {
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READONLY, &h) != ESP_OK) return false;
    CalBlob blob{};
    size_t len = sizeof blob;
    const esp_err_t err = nvs_get_blob(h, kKey, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof blob) return false;
    obs::Calibration v3;
    if (!calUnpackV3(blob, v3)) return false;
    out = v3;
    return calSave(out);                   // re-persist as v4, same key
}

bool calMigrateV2(obs::Calibration& out) {
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READONLY, &h) != ESP_OK) return false;
    CalBlobV2 blob{};
    size_t len = sizeof blob;
    const esp_err_t err = nvs_get_blob(h, kKey, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof blob) return false;
    obs::Calibration v2;
    if (!calUnpackV2(blob, v2)) return false;
    out = v2;
    return calSave(out);                   // re-persist as v4, same key
}

bool calLoadV1(obs::Calibration& out) {
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READONLY, &h) != ESP_OK) return false;
    CalBlobV1 blob{};
    size_t len = sizeof blob;
    const esp_err_t err = nvs_get_blob(h, kKey, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof blob) return false;
    return calUnpackV1(blob, out);
}

bool calLoad(obs::Calibration& out) {
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READONLY, &h) != ESP_OK) return false;
    CalBlob blob{};
    size_t len = sizeof blob;
    const esp_err_t err = nvs_get_blob(h, kKey, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof blob) return false;
    return calUnpack(blob, out);
}

bool calSave(const obs::Calibration& cal) {
    CalBlob blob{};
    calPack(cal, blob);
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READWRITE, &h) != ESP_OK) return false;
    const esp_err_t err = nvs_set_blob(h, kKey, &blob, sizeof blob);
    const esp_err_t cerr = (err == ESP_OK) ? nvs_commit(h) : err;
    nvs_close(h);
    return cerr == ESP_OK;
}

bool calErase() {
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READWRITE, &h) != ESP_OK) return false;
    const esp_err_t err = nvs_erase_key(h, kKey);
    const esp_err_t cerr = nvs_commit(h);
    nvs_close(h);
    return (err == ESP_OK || err == ESP_ERR_NVS_NOT_FOUND) && cerr == ESP_OK;
}

#endif  // ESP_PLATFORM



// -- IMU calibration -------------------------------------------------------

void imuCalPack(const float bias[3], const float mount[4], ImuCalBlob& out) {
    out = ImuCalBlob{};
    out.magic = kImuCalMagic;
    out.version = kImuCalVersion;
    for (int i = 0; i < 3; ++i) out.gyro_bias[i] = bias[i];
    for (int i = 0; i < 4; ++i) out.mount[i] = mount[i];
    out.crc = calCrc32(&out, offsetof(ImuCalBlob, crc));
}

bool imuCalUnpack(const ImuCalBlob& blob, float bias_out[3],
                  float mount_out[4]) {
    if (blob.magic != kImuCalMagic) return false;
    if (blob.version != kImuCalVersion) return false;
    if (blob.crc != calCrc32(&blob, offsetof(ImuCalBlob, crc))) return false;
    // A zero quaternion is not a rotation. A blob that passes CRC but carries
    // one is a bug upstream, not a calibration -- reject rather than
    // normalising it into something plausible.
    const float n = blob.mount[0] * blob.mount[0] +
                    blob.mount[1] * blob.mount[1] +
                    blob.mount[2] * blob.mount[2] +
                    blob.mount[3] * blob.mount[3];
    if (n < 0.9f || n > 1.1f) return false;
    for (int i = 0; i < 3; ++i) bias_out[i] = blob.gyro_bias[i];
    for (int i = 0; i < 4; ++i) mount_out[i] = blob.mount[i];
    return true;
}

#ifdef ESP_PLATFORM

bool imuCalLoad(float bias_out[3], float mount_out[4]) {
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READONLY, &h) != ESP_OK) return false;
    ImuCalBlob blob{};
    size_t len = sizeof blob;
    const esp_err_t err = nvs_get_blob(h, kImuKey, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof blob) return false;
    return imuCalUnpack(blob, bias_out, mount_out);
}

bool imuCalSave(const float bias[3], const float mount[4]) {
    ImuCalBlob blob{};
    imuCalPack(bias, mount, blob);
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READWRITE, &h) != ESP_OK) return false;
    const esp_err_t err = nvs_set_blob(h, kImuKey, &blob, sizeof blob);
    const esp_err_t cerr = (err == ESP_OK) ? nvs_commit(h) : err;
    nvs_close(h);
    return cerr == ESP_OK;
}

namespace {
constexpr uint32_t kGsMagic = 0x47535331;   // 'GSS1'
constexpr char kGsKey[] = "imu_gscale";
struct GyroScaleBlob { uint32_t magic; float scale[3]; uint32_t crc; };
}  // namespace

bool imuGyroScaleLoad(float scale_out[3]) {
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READONLY, &h) != ESP_OK) return false;
    GyroScaleBlob blob{};
    size_t len = sizeof blob;
    const esp_err_t err = nvs_get_blob(h, kGsKey, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof blob) return false;
    if (blob.magic != kGsMagic) return false;
    if (blob.crc != calCrc32(&blob, offsetof(GyroScaleBlob, crc))) return false;
    for (int i = 0; i < 3; ++i) {
        if (!(blob.scale[i] > 0.5f && blob.scale[i] < 2.0f)) return false;
        scale_out[i] = blob.scale[i];
    }
    return true;
}

bool imuGyroScaleSave(const float scale[3]) {
    GyroScaleBlob blob{};
    blob.magic = kGsMagic;
    for (int i = 0; i < 3; ++i) blob.scale[i] = scale[i];
    blob.crc = calCrc32(&blob, offsetof(GyroScaleBlob, crc));
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READWRITE, &h) != ESP_OK) return false;
    const esp_err_t err = nvs_set_blob(h, kGsKey, &blob, sizeof blob);
    const esp_err_t cerr = (err == ESP_OK) ? nvs_commit(h) : err;
    nvs_close(h);
    return cerr == ESP_OK;
}

bool imuCalErase() {
    nvs_handle_t h;
    if (nvs_open(kNs, NVS_READWRITE, &h) != ESP_OK) return false;
    nvs_erase_key(h, kImuKey);
    const esp_err_t cerr = nvs_commit(h);
    nvs_close(h);
    return cerr == ESP_OK;
}

#endif  // ESP_PLATFORM

}  // namespace robot

#pragma once
#include <string>
class MStatus {
public:
    enum MStatusCode { kSuccess = 0, kFailure = 1 };
    MStatus(MStatusCode c = kSuccess) : code(c) {}
    explicit operator bool() const { return code == kSuccess; }
    bool operator==(const MStatus& o) const { return code == o.code; }
    bool operator!=(const MStatus& o) const { return code != o.code; }
    bool operator==(MStatusCode c) const { return code == c; }
    bool operator!=(MStatusCode c) const { return code != c; }
    MStatusCode code;
};
namespace MS {
    static constexpr MStatus::MStatusCode kSuccess = MStatus::kSuccess;
    static constexpr MStatus::MStatusCode kFailure = MStatus::kFailure;
}
#define CHECK_MSTATUS_AND_RETURN_IT(st) do { if (!(st)) return (st); } while(0)

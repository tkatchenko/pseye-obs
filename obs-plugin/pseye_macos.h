#pragma once

namespace pseye {

void setCurrentThreadRealtimePriority();

class CaptureActivity {
public:
    CaptureActivity();
    ~CaptureActivity();

    CaptureActivity(const CaptureActivity &) = delete;
    CaptureActivity &operator=(const CaptureActivity &) = delete;

private:
    void *token_ = nullptr;
    unsigned int powerAssertion_ = 0;
};

} // namespace pseye

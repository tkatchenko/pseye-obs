#include "pseye_macos.h"

#import <Foundation/Foundation.h>

#include <IOKit/pwr_mgt/IOPMLib.h>
#include <pthread/qos.h>

namespace pseye {

void setCurrentThreadRealtimePriority() {
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
    [NSThread setThreadPriority:1.0];
}

CaptureActivity::CaptureActivity() {
    @autoreleasepool {
        const NSActivityOptions options = NSActivityUserInitiated | NSActivityLatencyCritical;
        id token = [[NSProcessInfo processInfo] beginActivityWithOptions:options reason:@"PS Eye camera capture"];
        token_ = [token retain];

        IOPMAssertionID assertion = kIOPMNullAssertionID;
        const IOReturn result = IOPMAssertionCreateWithName(kIOPMAssertionTypePreventUserIdleSystemSleep,
                                                            kIOPMAssertionLevelOn,
                                                            CFSTR("PS Eye camera capture"),
                                                            &assertion);
        if (result == kIOReturnSuccess) {
            powerAssertion_ = assertion;
        }
    }
}

CaptureActivity::~CaptureActivity() {
    if (powerAssertion_ != 0) {
        IOPMAssertionRelease(powerAssertion_);
        powerAssertion_ = 0;
    }

    if (!token_) {
        return;
    }

    @autoreleasepool {
        id token = static_cast<id>(token_);
        [[NSProcessInfo processInfo] endActivity:token];
        [token release];
        token_ = nullptr;
    }
}

} // namespace pseye

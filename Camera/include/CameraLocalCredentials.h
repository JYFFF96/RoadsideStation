#pragma once
// Public, credential-free wrapper. Put the actual fixed RTSP URL in
// Camera/include/CameraPrivateCredentials.h (gitignored), e.g.
// inline constexpr const char* kCameraRtspUrl = "rtsp://...";
// No INI file or runtime environment variable is required.
#if __has_include("CameraPrivateCredentials.h")
#include "CameraPrivateCredentials.h"
#else
inline constexpr const char* kCameraRtspUrl = "";
#endif

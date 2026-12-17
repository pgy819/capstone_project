#include "camera/frame_source.hpp"

namespace los {
std::unique_ptr<IFrameSource> make_libcamera_source(const CameraCfg&) { return nullptr; }
}  // namespace los

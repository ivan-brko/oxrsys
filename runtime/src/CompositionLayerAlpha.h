// SPDX-License-Identifier: MPL-2.0

#pragma once

#include <openxr/openxr.h>

namespace oxrsys::runtime
{

inline bool IsSourceAlphaProjectionLayerForStreaming(XrCompositionLayerFlags layerFlags,
                                                     bool passthroughEnabled,
                                                     bool hasUnderlayLayers = false)
{
    return passthroughEnabled &&
           !hasUnderlayLayers &&
           (layerFlags & XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT) != 0;
}

inline bool IsAlphaFrameForStreaming(XrEnvironmentBlendMode environmentBlendMode,
                                     bool hasSourceAlphaProjectionLayer)
{
    return environmentBlendMode == XR_ENVIRONMENT_BLEND_MODE_ALPHA_BLEND ||
           hasSourceAlphaProjectionLayer;
}

inline bool ShouldEnablePackedAlpha(bool passthroughEnabled,
                                    bool appAlphaBlendPassthrough,
                                    bool clientSupportsMixedRealityAlpha,
                                    bool appHasAlphaBlendFrame)
{
    return passthroughEnabled &&
           appAlphaBlendPassthrough &&
           clientSupportsMixedRealityAlpha &&
           appHasAlphaBlendFrame;
}

// The Quest client blends packed-alpha video as premultiplied colour. An alpha frame whose projection
// layer says its colour is straight (XR_COMPOSITION_LAYER_UNPREMULTIPLIED_ALPHA_BIT) is premultiplied
// before encode; an opaque frame keeps its colour, since its alpha is not streamed.
inline bool ShouldPremultiplyStreamedColor(XrCompositionLayerFlags projectionLayerFlags,
                                           bool alphaFrame)
{
    return alphaFrame &&
           (projectionLayerFlags & XR_COMPOSITION_LAYER_UNPREMULTIPLIED_ALPHA_BIT) != 0;
}

} // namespace oxrsys::runtime

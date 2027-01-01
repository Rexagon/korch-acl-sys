#pragma once

#include <stddef.h>
#include <stdint.h>

#define ACL_OK 0
#define ACL_ERR 1

typedef struct alignas(16) AclTransform {
    float translation[4];
    float rotation[4];
    float scale[4];
} AclTransform;

typedef struct AclContext AclContext;

typedef struct AclClipInfo {
    uint32_t joint_count;
    float duration;
    float sample_rate;
} AclClipInfo;

#ifdef FEATURE_COMPRESSION

typedef struct AclClip AclClip;

typedef struct AclJointDesc {
    uint32_t output_index;
    uint32_t parent_index;
    float precision;
    float shell_distance;
} AclJointDesc;

enum AclCompressionFlags {
    ACL_OPTIMIZE_LOOPS = 1 << 0,
    ACL_STRIP_TRIVIAL = 1 << 1,
    ACL_LOSSY_PREPROCESS = 1 << 2,
};

typedef struct AclCompressClipParams {
    uint32_t flags;
    uint32_t level;
    float keyframe_stripping_threshold;
    float keyframe_stripping_proportion;
} AclCompressClipParams;

#endif  // FEATURE_COMPRESSION

#ifdef __cplusplus
extern "C" {
#endif

AclContext* acl_context_create(const uint8_t* data, size_t size, AclClipInfo* out_info);
int32_t acl_context_sample(AclContext* context,
                           float time,
                           AclTransform* out_transforms,
                           size_t out_transform_size);
void acl_context_destroy(AclContext* context);

#ifdef FEATURE_COMPRESSION

int32_t acl_compress_clip(const AclJointDesc* joints,
                          uint32_t joint_count,
                          const AclTransform* samples,
                          size_t sample_count,
                          uint32_t samples_per_joint,
                          float sample_rate,
                          const AclCompressClipParams* config,
                          AclClip** out_clip,
                          char* error,
                          size_t error_capacity);
const uint8_t* acl_clip_get_data(const AclClip* clip, uint32_t* out_size);
void acl_clip_destroy(AclClip* clip);

#endif  // FEATURE_COMPRESSION

#ifdef __cplusplus
}
#endif

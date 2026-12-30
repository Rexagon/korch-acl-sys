#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct AclClip AclClip;

typedef struct AclTransform {
  float rotation[4];
  float translation[3];
  float scale[3];
} AclTransform;

typedef struct AclJointDesc {
  uint32_t parent_index;
  float precision;
  float shell_distance;
} AclJointDesc;

int32_t acl_compress_clip(const AclJointDesc *joints, uint32_t joint_count,
                          const AclTransform *samples, size_t sample_count,
                          uint32_t samples_per_joint, float sample_rate,
                          AclClip **out_clip, char *error,
                          size_t error_capacity);

const uint8_t *acl_clip_get_data(const AclClip *clip, uint32_t *out_size);

void acl_clip_destroy(AclClip *clip);

#ifdef __cplusplus
}
#endif

#include "acl_wrapper.h"

#include <acl/compression/compress.h>
#include <acl/compression/pre_process.h>
#include <acl/compression/track_array.h>
#include <acl/core/ansi_allocator.h>
#include <acl/core/compressed_tracks.h>

namespace {
static int32_t fail(char *error, size_t capacity, const char *message) {
  if (error != nullptr && capacity != 0) {
    std::snprintf(error, capacity, "%s", message);
  }
  return 1;
}

static bool valid_transform(const AclTransform &t) {
  for (float v : t.rotation) {
    if (!std::isfinite(v))
      return false;
  }

  for (float v : t.translation) {
    if (!std::isfinite(v))
      return false;
  }

  for (float v : t.scale) {
    if (!std::isfinite(v))
      return false;
  }

  return rtm::quat_is_normalized(rtm::quat_set(t.rotation[0], t.rotation[1],
                                               t.rotation[2], t.rotation[3]));
}

static rtm::vqvf to_rtm(const AclTransform &transform) {
  return rtm::vqv_set(
      rtm::quat_set(transform.rotation[0], transform.rotation[1],
                    transform.rotation[2], transform.rotation[3]),
      rtm::vector_set(transform.translation[0], transform.translation[1],
                      transform.translation[2], 0.0f),
      rtm::vector_set(transform.scale[0], transform.scale[1],
                      transform.scale[2], 0.0f));
}
} // namespace

struct AclClip {
  acl::ansi_allocator allocator;
  acl::compressed_tracks *tracks = nullptr;

  ~AclClip() {
    if (tracks != nullptr) {
      allocator.deallocate(tracks, tracks->get_size());
    }
  }
};

int32_t acl_compress_clip(const AclJointDesc *joints, uint32_t joint_count,
                          const AclTransform *samples, size_t sample_count,
                          uint32_t samples_per_joint, float sample_rate,
                          AclClip **out_clip, char *error,
                          size_t error_capacity) {
  if (out_clip == nullptr)
    return fail(error, error_capacity, "Missing output pointer");

  *out_clip = nullptr;

  if (joints == nullptr || samples == nullptr || joint_count == 0 ||
      samples_per_joint == 0 || !std::isfinite(sample_rate) ||
      sample_rate <= 0.0f) {
    return fail(error, error_capacity, "Invalid clip");
  }

  if (uint64_t(joint_count) * samples_per_joint != sample_count) {
    return fail(error, error_capacity, "Invalid sample count");
  }

  try {
    auto clip = std::make_unique<AclClip>();
    auto &allocator = clip->allocator;

    // One transform track per joint.
    acl::track_array_vqvf tracks(allocator, joint_count);

    for (uint32_t j = 0; j < joint_count; ++j) {
      const AclJointDesc &joint = joints[j];

      // Require topological order.
      if (joint.parent_index != UINT32_MAX && joint.parent_index >= j) {
        return fail(error, error_capacity, "Invalid parent");
      }

      if (!std::isfinite(joint.precision) ||
          !std::isfinite(joint.shell_distance) || joint.precision < 0.0f ||
          joint.shell_distance < 0.0f) {
        return fail(error, error_capacity, "Invalid joint metadata");
      }

      acl::track_desc_transformf desc;
      desc.output_index = j;
      desc.parent_index = joint.parent_index;
      desc.precision = joint.precision;
      desc.shell_distance = joint.shell_distance;
      desc.default_value = rtm::vqv_identity();

      // Allocate uncompressed samples for this joint.
      acl::track_vqvf track = acl::track_vqvf::make_reserve(
          desc, allocator, samples_per_joint, sample_rate);

      for (uint32_t s = 0; s < samples_per_joint; ++s) {
        const size_t index = size_t(j) * samples_per_joint + s;

        if (!valid_transform(samples[index])) {
          return fail(error, error_capacity, "Invalid transform sample");
        }

        track[s] = to_rtm(samples[index]);
      }

      tracks[j] = std::move(track);
    }

    // Preprocess using default settings (for now).
    acl::pre_process_settings_t pre_process_settings;
    pre_process_settings.actions = acl::pre_process_actions::recommended;
    pre_process_settings.precision_policy =
        acl::pre_process_precision_policy::lossless;

    auto result =
        acl::pre_process_track_list(allocator, pre_process_settings, tracks);
    if (result.any()) {
      return fail(error, error_capacity, result.c_str());
    }

    // Compress using default settings (for now).
    acl::compression_settings settings =
        acl::get_default_compression_settings();
    settings.level = acl::compression_level8::medium;
    settings.optimize_loops = false; // TODO

    acl::output_stats stats{};
    result = acl::compress_track_list(allocator, tracks, settings, clip->tracks,
                                      stats);
    if (result.any()) {
      return fail(error, error_capacity, result.c_str());
    }

    *out_clip = clip.release();
    return 0;
  } catch (const std::exception &e) {
    return fail(error, error_capacity, e.what());
  } catch (...) {
    return fail(error, error_capacity, "Unknown C++ exception");
  }
}

const uint8_t *acl_clip_get_data(const AclClip *clip, uint32_t *out_size) {
  if (out_size != nullptr) {
    *out_size = clip ? clip->tracks->get_size() : 0;
  }

  return clip ? reinterpret_cast<const uint8_t *>(clip->tracks) : nullptr;
}

void acl_clip_destroy(AclClip *clip) { delete clip; }

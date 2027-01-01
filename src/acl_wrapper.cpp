#include "acl_wrapper.h"

#include <acl/core/compressed_tracks.h>
#include <acl/core/sample_rounding_policy.h>
#include <acl/core/track_writer.h>
#include <acl/decompression/decompress.h>
#include <acl/decompression/decompression_settings.h>
#include <rtm/quatf.h>
#include <rtm/vector4f.h>

#include "acl/compression/compression_level.h"
#include "acl/core/track_types.h"

#ifdef FEATURE_COMPRESSION
#include <acl/compression/compress.h>
#include <acl/compression/pre_process.h>
#include <acl/compression/track_array.h>
#include <acl/core/ansi_allocator.h>
#endif  // FEATURE_COMPRESSION

namespace
{
#ifdef FEATURE_COMPRESSION
static int32_t fail(char* error, size_t capacity, const char* message)
{
    if (error != nullptr && capacity != 0) {
        std::snprintf(error, capacity, "%s", message);
    }
    return ACL_ERR;
}

static bool valid_transform(const AclTransform& t)
{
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

    return rtm::quat_is_normalized(rtm::quat_set(t.rotation[0], t.rotation[1], t.rotation[2], t.rotation[3]));
}

static rtm::vqvf to_rtm(const AclTransform& transform)
{
    return rtm::vqv_set(
        rtm::quat_set(transform.rotation[0],
                      transform.rotation[1],
                      transform.rotation[2],
                      transform.rotation[3]),
        rtm::vector_set(transform.translation[0], transform.translation[1], transform.translation[2], 0.0f),
        rtm::vector_set(transform.scale[0], transform.scale[1], transform.scale[2], 0.0f));
}
#endif  // FEATURE_COMPRESSION
}  // namespace


using DecompressionSettings = acl::default_transform_decompression_settings;

struct AclContext {
    acl::decompression_context<DecompressionSettings> context;
    uint32_t joint_count = 0;
};

struct PoseWriter : acl::track_writer {
    AclTransform* transforms;

    explicit PoseWriter(AclTransform* transforms)
        : transforms(transforms)
    {
    }

    void RTM_SIMD_CALL write_translation(uint32_t track_index, rtm::vector4f_arg0 translation)
    {
        rtm::vector_store(translation, transforms[track_index].translation);
    }
    void RTM_SIMD_CALL write_rotation(uint32_t track_index, rtm::quatf_arg0 rotation)
    {
        rtm::quat_store(rotation, transforms[track_index].rotation);
    }
    void RTM_SIMD_CALL write_scale(uint32_t track_index, rtm::vector4f_arg0 scale)
    {
        rtm::vector_store(scale, transforms[track_index].scale);
    }

    ACL_NO_DISCARD static constexpr acl::default_sub_track_mode get_default_scale_mode()
    {
        return acl::default_sub_track_mode::constant;
    }
};


AclContext* acl_context_create(const uint8_t* data, size_t size, AclClipInfo* out_info)
{
    if (data == nullptr || size < sizeof(acl::compressed_tracks)) {
        return nullptr;
    }

    // Require alignment to 16 bytes.
    if ((reinterpret_cast<uintptr_t>(data) & 0xf) != 0) {
        return nullptr;
    }

    try {
        // Parse data into tracks.
        const auto* tracks = acl::make_compressed_tracks(data);
        if (tracks == nullptr || tracks->get_size() != size) {
            return nullptr;
        }

        // Require one transform track per joint.
        if (tracks->get_track_type() != acl::track_type8::vqvf) {
            return nullptr;
        }

        // TEMP
        if (tracks->has_database() || !tracks->has_trivial_default_values()) {
            return nullptr;
        }

        auto result = std::make_unique<AclContext>();
        if (!result->context.initialize(*tracks)) {
            return nullptr;
        }

        // Write info.
        result->joint_count = tracks->get_num_tracks();
        if (out_info != nullptr) {
            out_info->joint_count = result->joint_count;
            out_info->duration = tracks->get_finite_duration();
            out_info->sample_rate = tracks->get_sample_rate();
        }

        return result.release();
    }
    catch (...) {
        return nullptr;
    }
}

int32_t acl_context_sample(AclContext* context,
                           float time,
                           AclTransform* out_transforms,
                           size_t out_transform_size)
{
    if (context == nullptr || out_transforms == nullptr || out_transform_size < context->joint_count ||
        !std::isfinite(time)) {
        return ACL_ERR;
    }

    PoseWriter writer(out_transforms);
    context->context.seek(time, acl::sample_rounding_policy::none);
    context->context.decompress_tracks(writer);
    return ACL_OK;
}

void acl_context_destroy(AclContext* context)
{
    delete context;
}


#ifdef FEATURE_COMPRESSION

struct AclClip {
    acl::ansi_allocator allocator;
    acl::compressed_tracks* tracks = nullptr;

    ~AclClip()
    {
        if (tracks != nullptr) {
            allocator.deallocate(tracks, tracks->get_size());
        }
    }
};


int32_t acl_compress_clip(const AclJointDesc* joints,
                          uint32_t joint_count,
                          const AclTransform* samples,
                          size_t sample_count,
                          uint32_t samples_per_joint,
                          float sample_rate,
                          const AclCompressClipParams* config,
                          AclClip** out_clip,
                          char* error,
                          size_t error_capacity)
{
    if (out_clip == nullptr)
        return fail(error, error_capacity, "Missing output pointer");

    *out_clip = nullptr;

    if (config == nullptr || joints == nullptr || samples == nullptr || joint_count == 0 ||
        samples_per_joint == 0 || !std::isfinite(sample_rate) || sample_rate <= 0.0f) {
        return fail(error, error_capacity, "Invalid clip");
    }

    if (uint64_t(joint_count) * samples_per_joint != sample_count) {
        return fail(error, error_capacity, "Invalid sample count");
    }

    try {
        auto clip = std::make_unique<AclClip>();
        auto& allocator = clip->allocator;

        // One transform track per joint.
        acl::track_array_vqvf tracks(allocator, joint_count);

        for (uint32_t j = 0; j < joint_count; ++j) {
            const AclJointDesc& joint = joints[j];

            // Require topological order.
            if (joint.parent_index != UINT32_MAX && joint.parent_index >= j) {
                return fail(error, error_capacity, "Invalid parent");
            }

            if (!std::isfinite(joint.precision) || !std::isfinite(joint.shell_distance) ||
                joint.precision < 0.0f || joint.shell_distance < 0.0f) {
                return fail(error, error_capacity, "Invalid joint metadata");
            }

            acl::track_desc_transformf desc;
            desc.output_index = joint.output_index;
            desc.parent_index = joint.parent_index;
            desc.precision = joint.precision;
            desc.shell_distance = joint.shell_distance;
            desc.default_value = rtm::vqv_identity();

            // Allocate uncompressed samples for this joint.
            acl::track_vqvf track =
                acl::track_vqvf::make_reserve(desc, allocator, samples_per_joint, sample_rate);

            for (uint32_t s = 0; s < samples_per_joint; ++s) {
                const size_t index = size_t(j) * samples_per_joint + s;

                if (!valid_transform(samples[index])) {
                    return fail(error, error_capacity, "Invalid transform sample");
                }

                track[s] = to_rtm(samples[index]);
            }

            tracks[j] = std::move(track);
        }

        // Preprocess.
        acl::pre_process_settings_t pre_process_settings;
        pre_process_settings.actions = acl::pre_process_actions::recommended;
        pre_process_settings.precision_policy = acl::pre_process_precision_policy::lossless;
        pre_process_settings.precision_policy = (config->flags & ACL_LOSSY_PREPROCESS) != 0
                                                    ? acl::pre_process_precision_policy::lossy
                                                    : acl::pre_process_precision_policy::lossless;

        auto result = acl::pre_process_track_list(allocator, pre_process_settings, tracks);
        if (result.any()) {
            return fail(error, error_capacity, result.c_str());
        }

        // Compress.
        acl::compression_settings settings = acl::get_default_compression_settings();
        switch (config->level) {
            case 0:
                settings.level = acl::compression_level8::lowest;
                break;
            case 1:
                settings.level = acl::compression_level8::low;
                break;
            case 2:
                settings.level = acl::compression_level8::medium;
                break;
            case 3:
                settings.level = acl::compression_level8::high;
                break;
            case 4:
                settings.level = acl::compression_level8::highest;
                break;
            case UINT32_MAX:
                settings.level = acl::compression_level8::automatic;
                break;
            default:
                return fail(error, error_capacity, "Invalid compression level");
        }
        settings.optimize_loops = (config->flags & ACL_OPTIMIZE_LOOPS) != 0;
        settings.keyframe_stripping.strip_trivial = (config->flags & ACL_STRIP_TRIVIAL) != 0;
        settings.keyframe_stripping.threshold = config->keyframe_stripping_threshold;
        settings.keyframe_stripping.proportion = config->keyframe_stripping_proportion;
        settings.transform_runtime_type = acl::transform_runtime_type_t::vqvf;
        if (auto settings_result = settings.is_valid(); settings_result.any()) {
            return fail(error, error_capacity, settings_result.c_str());
        }

        acl::output_stats stats{};
        result = acl::compress_track_list(allocator, tracks, settings, clip->tracks, stats);
        if (result.any()) {
            return fail(error, error_capacity, result.c_str());
        }

        *out_clip = clip.release();
        return ACL_OK;
    }
    catch (const std::exception& e) {
        return fail(error, error_capacity, e.what());
    }
    catch (...) {
        return fail(error, error_capacity, "Unknown C++ exception");
    }
}

const uint8_t* acl_clip_get_data(const AclClip* clip, uint32_t* out_size)
{
    if (out_size != nullptr) {
        *out_size = clip ? clip->tracks->get_size() : 0;
    }

    return clip ? reinterpret_cast<const uint8_t*>(clip->tracks) : nullptr;
}

void acl_clip_destroy(AclClip* clip)
{
    delete clip;
}

#endif  // FEATURE_COMPRESSION

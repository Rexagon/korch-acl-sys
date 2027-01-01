#[repr(C, align(16))]
#[derive(Clone, Copy, Debug)]
pub struct AclTransform {
    pub translation: [f32; 4],
    pub rotation: [f32; 4],
    pub scale: [f32; 4],
}

#[repr(C)]
pub struct AclContext {
    _private: [u8; 0],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct AclClipInfo {
    pub joint_count: u32,
    pub duration: f32,
    pub sample_rate: f32,
}

unsafe extern "C" {
    pub fn acl_context_create(
        data: *const u8,
        size: usize,
        out_info: *mut AclClipInfo,
    ) -> *mut AclContext;

    pub fn acl_context_sample(
        context: *mut AclContext,
        time: f32,
        out_transforms: *mut AclTransform,
        transform_count: usize,
    ) -> i32;

    pub fn acl_context_destroy(context: *mut AclContext);
}

#[cfg(feature = "compression")]
pub mod compression {
    use std::ffi::c_char;

    use super::AclTransform;

    #[repr(C)]
    #[derive(Clone, Copy, Debug, PartialEq)]
    pub struct AclJointDesc {
        /// Output track index or [`u32::MAX`] to skip.
        /// NOTE: Skipped tracks are still needed for precision error computation.
        pub output_index: u32,
        /// Parent index or [`u32::MAX`] if none.
        pub parent_index: u32,
        pub precision: f32,
        pub shell_distance: f32,
    }

    #[repr(C)]
    pub struct AclClip {
        _private: [u8; 0],
    }

    bitflags::bitflags! {
        #[repr(C)]
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub struct AclCompressionFlags: u32 {
            const OPTIMIZE_LOOPS = 1 << 0;
            const STRIP_TRIVIAL = 1 << 1;
            const LOSSY_PREPROCESS = 1 << 2;
        }
    }

    #[repr(u32)]
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum AclCompressionLevel {
        Lowest = 0,
        Low = 1,
        Medium = 2,
        High = 3,
        Highest = 4,
        Auto = u32::MAX,
    }

    #[repr(C)]
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct AclCompressionConfig {
        pub flags: AclCompressionFlags,
        pub level: AclCompressionLevel,
        pub keyframe_stripping_threshold: f32,
        pub keyframe_stripping_proportion: f32,
    }

    impl Default for AclCompressionConfig {
        fn default() -> Self {
            Self {
                flags: AclCompressionFlags::empty(),
                level: AclCompressionLevel::Auto,
                keyframe_stripping_threshold: 0.0,
                keyframe_stripping_proportion: 0.0,
            }
        }
    }

    unsafe extern "C" {
        pub fn acl_compress_clip(
            joints: *const AclJointDesc,
            joint_count: u32,
            samples: *const AclTransform,
            sample_count: usize,
            samples_per_joint: u32,
            sample_rate: f32,
            config: *const AclCompressionConfig,
            out_clip: *mut *mut AclClip,
            error: *mut c_char,
            error_capacity: usize,
        ) -> i32;

        pub fn acl_clip_get_data(clip: *const AclClip, out_size: *mut u32) -> *const u8;

        pub fn acl_clip_destroy(clip: *mut AclClip);
    }
}

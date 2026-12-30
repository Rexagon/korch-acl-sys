#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct AclTransform {
    pub rotation: [f32; 4],
    pub translation: [f32; 3],
    pub scale: [f32; 3],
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
    #[derive(Clone, Copy, Debug)]
    pub struct AclJointDesc {
        pub parent_index: u32,
        pub precision: f32,
        pub shell_distance: f32,
    }

    #[repr(C)]
    pub struct AclClip {
        _private: [u8; 0],
    }

    #[repr(C)]
    pub struct AclCompressClipParams {
        pub joints: *const AclJointDesc,
        pub joint_count: u32,
        pub samples: *const AclTransform,
        pub sample_count: usize,
        pub samples_per_joint: u32,
        pub sample_rate: f32,
    }

    unsafe extern "C" {
        pub fn acl_compress_clip(
            params: AclCompressClipParams,
            out_clip: *mut *mut AclClip,
            error: *mut c_char,
            error_capacity: usize,
        ) -> i32;

        pub fn acl_clip_get_data(clip: *const AclClip, out_size: *mut u32) -> *const u8;

        pub fn acl_clip_destroy(clip: *mut AclClip);
    }
}

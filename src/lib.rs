use std::ffi::c_char;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct AclTransform {
    pub rotation: [f32; 4],
    pub translation: [f32; 3],
    pub scale: [f32; 3],
}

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

unsafe extern "C" {
    pub fn acl_compress_clip(
        joints: *const AclJointDesc,
        joint_count: u32,
        samples: *const AclTransform,
        sample_count: usize,
        samples_per_joint: u32,
        sample_rate: f32,
        out_clip: *mut *mut AclClip,
        error: *mut c_char,
        error_capacity: usize,
    ) -> i32;

    pub fn acl_clip_get_data(clip: *const AclClip, out_size: *mut u32) -> *const u8;

    pub fn acl_clip_destroy(clip: *mut AclClip);
}

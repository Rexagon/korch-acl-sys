fn main() {
    let mut build = cc::Build::new();

    build
        .cpp(true)
        .file("src/acl_wrapper.cpp")
        .include("acl/includes")
        .include("acl/external/rtm/includes")
        .opt_level(3);

    if cfg!(feature = "compression") {
        build.define("FEATURE_COMPRESSION", None);
    }

    if build.get_compiler().is_like_msvc() {
        build.flag("/fp:precise").define("ACL_USE_POPCOUNT", None);
    } else {
        build
            .flag("-fno-fast-math")
            .flag("-ffp-contract=off")
            .flag("-mpopcnt")
            .flag("-mlzcnt");
    }

    build.compile("acl_wrapper");
}

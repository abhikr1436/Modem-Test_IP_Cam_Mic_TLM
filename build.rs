//! Builds the H.265 codecs from the pinned submodules in third_party/ as static libraries,
//! plus a small C bridge (src/h265_shim.c) so Rust never has to mirror their C structs.
//! Needs CMake and NASM on the build machine only; the exe links everything statically.

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src/h265_shim.c");
    for dir in ["third_party/x265/source", "third_party/libde265"] {
        assert!(
            std::path::Path::new(dir).join("CMakeLists.txt").exists(),
            "{dir} is missing: run `git submodule update --init`"
        );
    }

    // x265 (GPL-2.0): 8-bit, static, no CLI, assembly via NASM, static C runtime
    let x265 = cmake::Config::new("third_party/x265/source")
        .generator("Ninja") // CMake's Visual Studio generators lag new VS releases
        .define("ENABLE_SHARED", "OFF")
        .define("ENABLE_CLI", "OFF")
        .define("ENABLE_ASSEMBLY", "ON")
        .define("STATIC_LINK_CRT", "ON")
        .define("ENABLE_HDR10_PLUS", "OFF")
        .define("ENABLE_LIBNUMA", "OFF")
        // static C runtime, like the rest of the exe: no VC++ redistributable needed
        .define("CMAKE_MSVC_RUNTIME_LIBRARY", "MultiThreaded")
        .define("CMAKE_POLICY_DEFAULT_CMP0091", "NEW")
        .profile("Release")
        .build();

    // libde265 (LGPL-3.0): decoder only, static, no SDL, no tools
    let de265 = cmake::Config::new("third_party/libde265")
        .generator("Ninja")
        .define("BUILD_SHARED_LIBS", "OFF")
        .define("ENABLE_SDL", "OFF")
        .define("ENABLE_DECODER", "OFF")
        .define("ENABLE_ENCODER", "OFF")
        .define("WITH_FUZZERS", "OFF")
        // static C runtime, like the rest of the exe: no VC++ redistributable needed
        .define("CMAKE_MSVC_RUNTIME_LIBRARY", "MultiThreaded")
        .define("CMAKE_POLICY_DEFAULT_CMP0091", "NEW")
        .profile("Release")
        .build();

    cc::Build::new()
        .file("src/h265_shim.c")
        .include(x265.join("include"))
        .include(de265.join("include"))
        .define("LIBDE265_STATIC_BUILD", None)
        .static_crt(true)
        .compile("h265_shim");

    for out in [&x265, &de265] {
        println!(
            "cargo:rustc-link-search=native={}",
            out.join("lib").display()
        );
    }
    println!("cargo:rustc-link-lib=static=x265-static");
    println!("cargo:rustc-link-lib=static=libde265"); // its CMake names the MSVC library libde265.lib
}

# PPC64LE SIMD Support for zlib-rs

## Constraints

- **Stable Rust only** (MSRV 1.75, edition 2021)
- All PPC64 intrinsics (`core::arch::powerpc64`) are **nightly-only** (`#![feature(stdarch_powerpc)]`)
- `#[target_feature(enable = "altivec")]` is **nightly-only** for PPC64 (`#![feature(powerpc_target_feature)]`)
- `is_powerpc64_feature_detected!` is **nightly-only** (`#![feature(stdarch_powerpc_feature_detection)]`)
- **`core::arch::asm!`** is stable (since Rust 1.59) — this is our SIMD escape hatch
- **`#[cfg(target_feature = "altivec")]`** is stable — compile-time detection works

## Design: Follow the wasm32 Pattern

Since runtime detection is unavailable on stable, PPC64 SIMD uses the same model as wasm32/simd128:

- **Compile-time only** feature detection via `cfg!(target_feature = "altivec")` / `cfg!(target_feature = "vsx")`
- Users enable SIMD by passing `-C target-feature=+altivec,+vsx` (or `-C target-cpu=pwr8`)
- No runtime detection; if compiled without the flags, scalar fallback is used
- SIMD instructions emitted via `core::arch::asm!` (inline assembly)

## Reference: zlib-ng PPC64LE Implementations

| Component | ISA Level | Key Intrinsic | Algorithm | Bytes/Iter |
|---|---|---|---|---|
| **Adler32** | POWER8/VSX | `vec_sum4s`, `vec_msum` | Vectorized s1/s2 accumulation | 16 |
| **CRC32** | POWER8/VSX+Crypto | `vpmsumd` (poly multiply) | 8-way parallel folding, Barrett reduction | 128 |
| **Slide Hash** | POWER8/AltiVec | `vec_subs` (saturating sub) | Subtract wsize, clamp to 0 | 16 |
| **Compare256** | POWER9 | `vec_cmpne`, `vec_cntlz_lsbb` | 16-byte compare, count matching prefix | 16 |
| **Chunkset** | POWER8/VSX | `vec_splats`, `vec_xl/xst` | Splat patterns, 16-byte chunk copies | 16 |

---

## Phase 1 — Easy Components (Initial PR)

### 1A. `cpu_features.rs` — PPC64 Feature Detection

Add compile-time-only detection functions following the wasm32 pattern:

```rust
#[inline(always)]
pub fn is_enabled_altivec() -> bool {
    #[cfg(target_arch = "powerpc64")]
    {
        cfg!(target_feature = "altivec")
    }
    #[cfg(not(target_arch = "powerpc64"))]
    false
}

#[inline(always)]
pub fn is_enabled_vsx() -> bool {
    #[cfg(target_arch = "powerpc64")]
    {
        cfg!(target_feature = "vsx")
    }
    #[cfg(not(target_arch = "powerpc64"))]
    false
}

#[inline(always)]
pub fn is_enabled_power9() -> bool {
    #[cfg(target_arch = "powerpc64")]
    {
        cfg!(target_feature = "power9-altivec")
    }
    #[cfg(not(target_arch = "powerpc64"))]
    false
}
```

### 1B. `deflate/slide_hash.rs` — Auto-Vectorized Slide Hash

Easiest win. Since `#[target_feature(enable = "altivec")]` is nightly-only, we rely on
the compiler auto-vectorizing the generic code when `-C target-feature=+altivec` is
passed at build time. Just add a dispatch arm selecting chunk size 16 (128-bit AltiVec
vectors / 8 × u16):

```rust
#[cfg(target_arch = "powerpc64")]
mod ppc {
    pub fn slide_hash_chain(table: &mut [u16], wsize: u16) {
        super::generic_slide_hash_chain::<16>(table, wsize);
    }
}
```

Dispatch:

```rust
#[cfg(target_arch = "powerpc64")]
if is_enabled_altivec() {
    return ppc::slide_hash_chain(table, wsize);
}
```

### 1C. `inflate/writer.rs` — 16-Byte Chunk Copy Dispatch

Zero new SIMD code. Add dispatch arms selecting chunk size 16 (AltiVec register width):

```rust
#[cfg(target_arch = "powerpc64")]
if crate::cpu_features::is_enabled_altivec() {
    return self.copy_match_help::<16>(offset_from_end, length);
}
```

Same for `extend_from_window_runtime_dispatch`.

### 1D. `deflate/compare256.rs` — POWER9 Compare256 (Inline ASM)

Inline assembly for two POWER9 instructions:

- `vcmpneb` — vector compare not equal byte (produces byte mask)
- `vctzlsbb` — count trailing zero least-significant byte bits

Algorithm (from zlib-ng `compare256_power9.c`):

1. Load 16 bytes from each pointer
2. `vcmpneb` — compare, producing 0xFF for mismatching bytes
3. `vctzlsbb` — count trailing zero bytes = number of matching bytes from start
4. If count < 16, return accumulated match length + count
5. Loop up to 16 iterations (16 × 16 = 256 bytes max)

Fallback: POWER8 (no `vcmpneb`/`vctzlsbb`) uses scalar `rust::compare256`.

```rust
#[cfg(target_arch = "powerpc64")]
mod ppc {
    /// POWER9 compare256 using vcmpneb + vctzlsbb inline asm
    pub unsafe fn compare256_power9(src0: &[u8; 256], src1: &[u8; 256]) -> usize {
        // inline asm implementation
    }
}
```

Dispatch:

```rust
#[cfg(target_arch = "powerpc64")]
if is_enabled_power9() {
    return unsafe { ppc::compare256_power9(src0, src1) };
}
```

---

## Phase 2 — Complex Components (Future PRs)

### 2A. `adler32/ppc.rs` — VSX Vectorized Adler32

Port of zlib-ng's `adler32_power8.c`. Requires inline asm for:

- `lxvb16x` — 16-byte vector load
- `vsum4ubs` — sum groups of 4 bytes to u32 (s1 accumulation)
- `vmsumubm` — multiply-sum bytes by weight vector `{16,15,...,1}` (s2 accumulation)
- Vector add/shift for horizontal reduction

Algorithm: Process 16 bytes/iteration, accumulate s1 (byte sums) and s2 (weighted byte
sums), reduce mod 65521 every NMAX (5552) bytes.

### 2B. `crc32/ppc.rs` — Polynomial Folding CRC32

Port of zlib-ng's `crc32_power8.c`. Most complex component. Requires inline asm for:

- `vpmsumd` — vector polynomial multiply-sum doubleword (POWER8 crypto extension)
- `vpmsumw` — vector polynomial multiply-sum word
- Standard VSX loads, XORs, shifts

Algorithm: 8-way parallel polynomial folding (128 bytes/iteration), reduce to 64 bits,
Barrett reduction to 32-bit CRC. Needs pre-computed constant tables.

---

## CI Addition

Add `powerpc64le-unknown-linux-gnu` to the CI matrix (cross-compilation + QEMU, similar
to existing `s390x` target):

```yaml
- target: powerpc64le-unknown-linux-gnu
  # Pass SIMD flags for testing
  rustflags: "-C target-feature=+altivec,+vsx"
```

---

## File Change Summary

| File | Phase | Change |
|---|---|---|
| `zlib-rs/src/cpu_features.rs` | 1A | Add `is_enabled_altivec()`, `is_enabled_vsx()`, `is_enabled_power9()` |
| `zlib-rs/src/deflate/slide_hash.rs` | 1B | Add `mod ppc` + dispatch arm |
| `zlib-rs/src/inflate/writer.rs` | 1C | Add `#[cfg(target_arch = "powerpc64")]` dispatch arms (2 functions) |
| `zlib-rs/src/deflate/compare256.rs` | 1D | Add `mod ppc` with inline asm + dispatch arm |
| `zlib-rs/src/adler32.rs` | 2A | Add `mod ppc` + dispatch arm |
| `zlib-rs/src/adler32/ppc.rs` | 2A | **New file** — VSX adler32 via inline asm |
| `zlib-rs/src/crc32.rs` | 2B | Add `mod ppc` + dispatch arms |
| `zlib-rs/src/crc32/ppc.rs` | 2B | **New file** — polynomial CRC32 via inline asm |
| `.github/workflows/checks.yaml` | CI | Add ppc64le target |

---

## Risks and Notes

1. **No runtime detection on stable** — binaries must be compiled with the right
   `-C target-feature` flags. This matches how wasm32 SIMD works in this project.
2. **Inline asm complexity** — CRC32 polynomial folding in inline asm is error-prone.
   The C version relies on compiler builtins (`__builtin_crypto_vpmsumd`) that abstract
   away register allocation.
3. **Testing** — QEMU user-mode emulation supports PPC64LE for functional testing.
   Performance testing requires actual POWER hardware.
4. **POWER9 compare256** — Falls back to scalar on POWER8. Acceptable since POWER8 is
   increasingly rare.
5. **Future: when Rust stabilizes PPC64 intrinsics**, inline asm can be replaced with
   cleaner intrinsic calls. The dispatch structure won't need to change.

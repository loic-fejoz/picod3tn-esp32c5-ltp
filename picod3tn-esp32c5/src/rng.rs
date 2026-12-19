//! Custom `getrandom` backends for ESP32-C5 (`no_std`).
//!
//! `hardy-bpv7` transitively pulls in both `getrandom` v0.2 and v0.4. Both
//! versions are wired here to `esp_hal::rng::Rng`.
//!
//! # Entropy Caveat
//!
//! On ESP32-C5, `esp_hal::rng::Rng` produces pseudo-random bytes until an
//! analog/RF entropy source (Wi-Fi/ESP-NOW or ADC `TrngSource`) is enabled.
//! Phase 1 enables the Wi-Fi radio, which activates hardware TRNG entropy.

use esp_hal::rng::Rng;

fn fill_random(dest: &mut [u8]) {
    Rng::new().read(dest);
}

fn esp_getrandom_v02(dest: &mut [u8]) -> Result<(), getrandom::Error> {
    fill_random(dest);
    Ok(())
}

getrandom::register_custom_getrandom!(esp_getrandom_v02);

#[unsafe(no_mangle)]
unsafe extern "Rust" fn __getrandom_v03_custom(
    dest: *mut u8,
    len: usize,
) -> Result<(), getrandom04::Error> {
    if len == 0 {
        return Ok(());
    }
    if dest.is_null() {
        return Err(getrandom04::Error::UNEXPECTED);
    }
    // SAFETY: `len > 0` and `dest` is non-null; the `getrandom` caller
    // guarantees `dest` points to `len` writable bytes.
    let slice = unsafe { core::slice::from_raw_parts_mut(dest, len) };
    fill_random(slice);
    Ok(())
}

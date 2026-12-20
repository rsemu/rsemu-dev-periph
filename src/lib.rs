//! The `dev-periph` family's registration (`docs/split/design.md` §1.2,
//! row 25): the small parts on a board's I²C and GPIO — touch controllers,
//! PMICs and chargers, an RTC, a fuel gauge, a keypad, a camera sensor, a
//! barcode scanner and the generic I²C register file and bridge.
//!
//! Each device has its own feature gate. [`register`] adds the enabled
//! components to a catalog.

#![cfg_attr(not(feature = "std"), no_std)]
#![cfg_attr(docsrs, feature(doc_cfg))]

extern crate alloc;

/// Package version of this crate, for recording the build alongside a snapshot.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

#[cfg(feature = "dev-adp5587")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-adp5587")))]
pub mod adp5587;

#[cfg(feature = "dev-ak77xx")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ak77xx")))]
pub mod ak77xx;

#[cfg(feature = "dev-axp192")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-axp192")))]
pub mod axp192;

#[cfg(feature = "dev-bq2560x")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-bq2560x")))]
pub mod bq2560x;

#[cfg(feature = "dev-bq27520")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-bq27520")))]
pub mod bq27520;

#[cfg(feature = "dev-bu21023")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-bu21023")))]
pub mod bu21023;

#[cfg(feature = "dev-cst3xx")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-cst3xx")))]
pub mod cst3xx;

#[cfg(feature = "dev-cst816s")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-cst816s")))]
pub mod cst816s;
#[cfg(feature = "dev-xpt2046")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-xpt2046")))]
pub mod xpt2046;

#[cfg(feature = "dev-ft6x06")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-ft6x06")))]
pub mod ft6x06;

#[cfg(feature = "dev-gt911")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-gt911")))]
pub mod gt911;

#[cfg(feature = "dev-npm1300")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-npm1300")))]
pub mod npm1300;

#[cfg(feature = "dev-pca9420")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-pca9420")))]
pub mod pca9420;

#[cfg(feature = "dev-rx8581")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-rx8581")))]
pub mod rx8581;

#[cfg(feature = "dev-sgm7220")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-sgm7220")))]
pub mod sgm7220;

#[cfg(feature = "dev-drv2624")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-drv2624")))]
pub mod drv2624;

#[cfg(feature = "dev-stwlc32")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stwlc32")))]
pub mod stwlc32;

#[cfg(feature = "dev-stc3115")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-stc3115")))]
pub mod stc3115;

#[cfg(feature = "dev-thd89")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-thd89")))]
pub mod thd89;

#[cfg(feature = "dev-camera")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-camera")))]
pub mod camera;

#[cfg(feature = "dev-keypad-matrix")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-keypad-matrix")))]
pub mod keypad;

#[cfg(feature = "dev-rotary-encoder")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-rotary-encoder")))]
pub mod rotary;

#[cfg(feature = "dev-gm65")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-gm65")))]
pub mod gm65;
#[cfg(feature = "dev-st8034")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-st8034")))]
pub mod st8034;

#[cfg(feature = "dev-i2c-regfile")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-i2c-regfile")))]
pub mod i2c_regfile;

#[cfg(feature = "dev-i2c-bridge")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-i2c-bridge")))]
pub mod i2c_bridge;

#[cfg(any(
    feature = "dev-bu21023",
    feature = "dev-ft6x06",
    feature = "dev-gt911",
    feature = "dev-cst3xx",
    feature = "dev-cst816s",
    feature = "dev-xpt2046"
))]
pub mod touch;

#[cfg(any(feature = "dev-keypad-matrix", feature = "dev-stm32-tsc"))]
pub mod keys;

/// Register the `dev-periph` components this build has with a
/// [`Catalog`](rsemu_core::machine::Catalog), under the family key `dev-periph`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
// Every component is optional, and a build with none still compiles this
// module.
#[allow(unused_variables)]
pub fn register(c: &mut rsemu_core::machine::Catalog) -> rsemu_core::Result<()> {
    c.versioned_family("dev-periph", crate::VERSION, |c| {
        #[cfg(feature = "dev-i2c-regfile")]
        c.add_classes(
            crate::i2c_regfile::register,
            crate::i2c_regfile::bind,
            [crate::i2c_regfile::schema()],
        )?;
        #[cfg(feature = "dev-i2c-bridge")]
        c.add_classes(
            crate::i2c_bridge::register,
            crate::i2c_bridge::bind,
            [crate::i2c_bridge::schema()],
        )?;
        #[cfg(feature = "dev-ak77xx")]
        c.add_classes(
            crate::ak77xx::register,
            crate::ak77xx::bind,
            [crate::ak77xx::schema()],
        )?;
        #[cfg(feature = "dev-bu21023")]
        c.add_classes(
            crate::bu21023::register,
            crate::bu21023::bind,
            [crate::bu21023::schema()],
        )?;
        #[cfg(feature = "dev-ft6x06")]
        c.add_classes(
            crate::ft6x06::register,
            crate::ft6x06::bind,
            [crate::ft6x06::schema()],
        )?;
        #[cfg(feature = "dev-gt911")]
        c.add_classes(
            crate::gt911::register,
            crate::gt911::bind,
            [crate::gt911::schema()],
        )?;
        #[cfg(feature = "dev-cst3xx")]
        c.add_classes(
            crate::cst3xx::register,
            crate::cst3xx::bind,
            [crate::cst3xx::schema()],
        )?;
        #[cfg(feature = "dev-cst816s")]
        c.add_classes(
            crate::cst816s::register,
            crate::cst816s::bind,
            [crate::cst816s::schema()],
        )?;
        #[cfg(feature = "dev-xpt2046")]
        c.add_classes(
            crate::xpt2046::register,
            crate::xpt2046::bind,
            [crate::xpt2046::schema()],
        )?;
        #[cfg(feature = "dev-thd89")]
        c.add_classes(
            crate::thd89::register,
            crate::thd89::bind,
            [crate::thd89::schema()],
        )?;
        #[cfg(feature = "dev-camera")]
        c.add_classes(
            crate::camera::sensor::register,
            crate::camera::sensor::bind,
            [crate::camera::sensor::schema()],
        )?;
        #[cfg(feature = "dev-rx8581")]
        c.add_classes(
            crate::rx8581::register,
            crate::rx8581::bind,
            [crate::rx8581::schema()],
        )?;
        #[cfg(feature = "dev-stc3115")]
        c.add_classes(
            crate::stc3115::register,
            crate::stc3115::bind,
            [crate::stc3115::schema()],
        )?;
        #[cfg(feature = "dev-pca9420")]
        c.add_classes(
            crate::pca9420::register,
            crate::pca9420::bind,
            [crate::pca9420::schema()],
        )?;
        #[cfg(feature = "dev-sgm7220")]
        c.add_classes(
            crate::sgm7220::register,
            crate::sgm7220::bind,
            [crate::sgm7220::schema()],
        )?;
        #[cfg(feature = "dev-drv2624")]
        c.add_classes(
            crate::drv2624::register,
            crate::drv2624::bind,
            [crate::drv2624::schema()],
        )?;
        #[cfg(feature = "dev-stwlc32")]
        c.add_classes(
            crate::stwlc32::register,
            crate::stwlc32::bind,
            [crate::stwlc32::schema()],
        )?;
        #[cfg(feature = "dev-bq2560x")]
        c.add_classes(
            crate::bq2560x::register,
            crate::bq2560x::bind,
            [crate::bq2560x::schema()],
        )?;
        #[cfg(feature = "dev-bq27520")]
        c.add_classes(
            crate::bq27520::register,
            crate::bq27520::bind,
            [crate::bq27520::schema()],
        )?;
        #[cfg(feature = "dev-gm65")]
        c.add_classes(
            crate::gm65::register,
            crate::gm65::bind,
            [crate::gm65::schema()],
        )?;
        #[cfg(feature = "dev-st8034")]
        c.add_classes(
            crate::st8034::register,
            crate::st8034::bind,
            [crate::st8034::schema()],
        )?;
        #[cfg(feature = "dev-axp192")]
        c.add_classes(
            crate::axp192::register,
            crate::axp192::bind,
            [crate::axp192::schema()],
        )?;
        #[cfg(feature = "dev-npm1300")]
        c.add_classes(
            crate::npm1300::register,
            crate::npm1300::bind,
            [crate::npm1300::schema()],
        )?;
        #[cfg(feature = "dev-adp5587")]
        c.add_classes(
            crate::adp5587::register,
            crate::adp5587::bind,
            [crate::adp5587::schema()],
        )?;
        #[cfg(feature = "dev-keypad-matrix")]
        c.add_classes(
            crate::keypad::register,
            crate::keypad::bind,
            [crate::keypad::schema()],
        )?;
        #[cfg(feature = "dev-rotary-encoder")]
        c.add_classes(
            crate::rotary::register,
            crate::rotary::bind,
            [crate::rotary::schema()],
        )?;
        #[cfg(feature = "dev-bu21023")]
        c.add_input_hook(touch::TOUCH_HOOK);
        #[cfg(feature = "dev-ft6x06")]
        c.add_input_hook(touch::PANEL_HOOK);
        #[cfg(feature = "dev-gt911")]
        c.add_input_hook(touch::GT911_HOOK);
        #[cfg(feature = "dev-cst3xx")]
        c.add_input_hook(touch::CST3XX_HOOK);
        #[cfg(feature = "dev-cst816s")]
        c.add_input_hook(touch::CST816S_HOOK);
        #[cfg(feature = "dev-xpt2046")]
        c.add_input_hook(touch::XPT2046_HOOK);
        #[cfg(feature = "dev-keypad-matrix")]
        c.add_input_hook(keys::HOOK);
        Ok(())
    })
}

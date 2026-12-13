//! The `dev-periph` family's registration (`docs/split/design.md` §1.2,
//! row 25): the small parts on a board's I²C and GPIO — touch controllers,
//! PMICs and chargers, an RTC, a fuel gauge, a keypad, a camera sensor, a
//! barcode scanner and the generic I²C register file and bridge.
//!
//! The family spans several modules of `crate::dev`, none of which is
//! compiled for every member, so its `register` lives here, always compiled,
//! with one `#[cfg]` arm per component.

#![cfg_attr(not(feature = "std"), no_std)]
#![cfg_attr(docsrs, feature(doc_cfg))]

extern crate alloc;

/// Package version of this crate, for recording the build alongside a snapshot.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

// Path-preserving imports (rsemu docs/split/design.md §1.1). The code here
// moved out of the rsemu monolith and still names `crate::core::…`,
// `crate::dev::…` and so on; these resolve those paths to the crates that
// hold them now. Transitional: the paths can be rewritten to the direct form
// at leisure.
#[allow(unused_imports)]
use rsemu_bus as bus;
#[allow(unused_imports)]
use rsemu_core as core;
#[allow(unused_imports)]
use rsemu_core::host;
#[allow(unused_imports)]
use rsemu_core::machine;
#[allow(unused_imports)]
pub(crate) mod dev {
    pub(crate) use crate as periph;
    #[cfg(feature = "dev-adp5587")]
    pub(crate) use crate::adp5587;
    #[cfg(feature = "dev-ak77xx")]
    pub(crate) use crate::ak77xx;
    #[cfg(feature = "dev-axp192")]
    pub(crate) use crate::axp192;
    #[cfg(feature = "dev-bq2560x")]
    pub(crate) use crate::bq2560x;
    #[cfg(feature = "dev-bu21023")]
    pub(crate) use crate::bu21023;
    #[cfg(feature = "dev-camera")]
    pub(crate) use crate::camera;
    #[cfg(feature = "dev-cst3xx")]
    pub(crate) use crate::cst3xx;
    #[cfg(feature = "dev-drv2624")]
    pub(crate) use crate::drv2624;
    #[cfg(feature = "dev-ft6x06")]
    pub(crate) use crate::ft6x06;
    #[cfg(feature = "dev-gm65")]
    pub(crate) use crate::gm65;
    #[cfg(feature = "dev-gt911")]
    pub(crate) use crate::gt911;
    #[cfg(feature = "dev-i2c-bridge")]
    pub(crate) use crate::i2c_bridge;
    #[cfg(feature = "dev-i2c-regfile")]
    pub(crate) use crate::i2c_regfile;
    #[cfg(feature = "dev-keypad-matrix")]
    pub(crate) use crate::keypad;
    #[cfg(feature = "dev-npm1300")]
    pub(crate) use crate::npm1300;
    #[cfg(feature = "dev-pca9420")]
    pub(crate) use crate::pca9420;
    #[cfg(feature = "dev-rx8581")]
    pub(crate) use crate::rx8581;
    #[cfg(feature = "dev-sgm7220")]
    pub(crate) use crate::sgm7220;
    #[cfg(feature = "dev-stc3115")]
    pub(crate) use crate::stc3115;
    #[cfg(feature = "dev-stwlc32")]
    pub(crate) use crate::stwlc32;
    #[cfg(feature = "dev-thd89")]
    pub(crate) use crate::thd89;
    pub(crate) use rsemu_core::dev::*;
    pub(crate) use rsemu_core::dt::fdt;
}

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

#[cfg(feature = "dev-bu21023")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-bu21023")))]
pub mod bu21023;

#[cfg(feature = "dev-cst3xx")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-cst3xx")))]
pub mod cst3xx;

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

#[cfg(feature = "dev-gm65")]
#[cfg_attr(docsrs, doc(cfg(feature = "dev-gm65")))]
pub mod gm65;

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
    feature = "dev-cst3xx"
))]
pub mod touch;

#[cfg(any(feature = "dev-keypad-matrix", feature = "dev-stm32-tsc"))]
pub mod keys;

/// Register the `dev-periph` components this build has with a
/// [`Catalog`](crate::machine::Catalog), under the family key `dev-periph`: its
/// classes, bindings, schemas and snapshot migrations (`docs/split/design.md`
/// §2.1). A second call is a no-op.
///
/// # Errors
///
/// If another family already claimed one of the classes or migration steps.
// Every component is optional, and a build with none still compiles this
// module.
#[allow(unused_variables)]
pub fn register(c: &mut crate::machine::Catalog) -> crate::core::Result<()> {
    c.versioned_family("dev-periph", crate::VERSION, |c| {
        #[cfg(feature = "dev-i2c-regfile")]
        c.add_classes(
            crate::dev::i2c_regfile::register,
            crate::dev::i2c_regfile::bind,
            [crate::dev::i2c_regfile::schema()],
        )?;
        #[cfg(feature = "dev-i2c-bridge")]
        c.add_classes(
            crate::dev::i2c_bridge::register,
            crate::dev::i2c_bridge::bind,
            [crate::dev::i2c_bridge::schema()],
        )?;
        #[cfg(feature = "dev-ak77xx")]
        c.add_classes(
            crate::dev::ak77xx::register,
            crate::dev::ak77xx::bind,
            [crate::dev::ak77xx::schema()],
        )?;
        #[cfg(feature = "dev-bu21023")]
        c.add_classes(
            crate::dev::bu21023::register,
            crate::dev::bu21023::bind,
            [crate::dev::bu21023::schema()],
        )?;
        #[cfg(feature = "dev-ft6x06")]
        c.add_classes(
            crate::dev::ft6x06::register,
            crate::dev::ft6x06::bind,
            [crate::dev::ft6x06::schema()],
        )?;
        #[cfg(feature = "dev-gt911")]
        c.add_classes(
            crate::dev::gt911::register,
            crate::dev::gt911::bind,
            [crate::dev::gt911::schema()],
        )?;
        #[cfg(feature = "dev-cst3xx")]
        c.add_classes(
            crate::dev::cst3xx::register,
            crate::dev::cst3xx::bind,
            [crate::dev::cst3xx::schema()],
        )?;
        #[cfg(feature = "dev-thd89")]
        c.add_classes(
            crate::dev::thd89::register,
            crate::dev::thd89::bind,
            [crate::dev::thd89::schema()],
        )?;
        #[cfg(feature = "dev-camera")]
        c.add_classes(
            crate::dev::camera::sensor::register,
            crate::dev::camera::sensor::bind,
            [crate::dev::camera::sensor::schema()],
        )?;
        #[cfg(feature = "dev-rx8581")]
        c.add_classes(
            crate::dev::rx8581::register,
            crate::dev::rx8581::bind,
            [crate::dev::rx8581::schema()],
        )?;
        #[cfg(feature = "dev-stc3115")]
        c.add_classes(
            crate::dev::stc3115::register,
            crate::dev::stc3115::bind,
            [crate::dev::stc3115::schema()],
        )?;
        #[cfg(feature = "dev-pca9420")]
        c.add_classes(
            crate::dev::pca9420::register,
            crate::dev::pca9420::bind,
            [crate::dev::pca9420::schema()],
        )?;
        #[cfg(feature = "dev-sgm7220")]
        c.add_classes(
            crate::dev::sgm7220::register,
            crate::dev::sgm7220::bind,
            [crate::dev::sgm7220::schema()],
        )?;
        #[cfg(feature = "dev-drv2624")]
        c.add_classes(
            crate::dev::drv2624::register,
            crate::dev::drv2624::bind,
            [crate::dev::drv2624::schema()],
        )?;
        #[cfg(feature = "dev-stwlc32")]
        c.add_classes(
            crate::dev::stwlc32::register,
            crate::dev::stwlc32::bind,
            [crate::dev::stwlc32::schema()],
        )?;
        #[cfg(feature = "dev-bq2560x")]
        c.add_classes(
            crate::dev::bq2560x::register,
            crate::dev::bq2560x::bind,
            [crate::dev::bq2560x::schema()],
        )?;
        #[cfg(feature = "dev-gm65")]
        c.add_classes(
            crate::dev::gm65::register,
            crate::dev::gm65::bind,
            [crate::dev::gm65::schema()],
        )?;
        #[cfg(feature = "dev-axp192")]
        c.add_classes(
            crate::dev::axp192::register,
            crate::dev::axp192::bind,
            [crate::dev::axp192::schema()],
        )?;
        #[cfg(feature = "dev-npm1300")]
        c.add_classes(
            crate::dev::npm1300::register,
            crate::dev::npm1300::bind,
            [crate::dev::npm1300::schema()],
        )?;
        #[cfg(feature = "dev-adp5587")]
        c.add_classes(
            crate::dev::adp5587::register,
            crate::dev::adp5587::bind,
            [crate::dev::adp5587::schema()],
        )?;
        #[cfg(feature = "dev-keypad-matrix")]
        c.add_classes(
            crate::dev::keypad::register,
            crate::dev::keypad::bind,
            [crate::dev::keypad::schema()],
        )?;
        #[cfg(feature = "dev-bu21023")]
        c.add_input_hook(touch::TOUCH_HOOK);
        #[cfg(feature = "dev-ft6x06")]
        c.add_input_hook(touch::PANEL_HOOK);
        #[cfg(feature = "dev-gt911")]
        c.add_input_hook(touch::GT911_HOOK);
        #[cfg(feature = "dev-cst3xx")]
        c.add_input_hook(touch::CST3XX_HOOK);
        #[cfg(feature = "dev-keypad-matrix")]
        c.add_input_hook(keys::HOOK);
        Ok(())
    })
}

//! Touch screens driven by an absolute pointer.
//!
//! Pressing the left button touches the screen, dragging moves the contact
//! and releasing the button lifts it. The XPT2046 uses its configured
//! pointer pressure. The ROHM BU21023 scales pixels to its own range.
//! The FT6x06, GT911, CST3xx and CST816S receive display coordinates
//! through their named touch ports and apply their mounting transforms.
//!
//! Frontends record pointer events before delivery. Replay passes them
//! through the same translation.

#[cfg(feature = "dev-bu21023")]
use alloc::sync::Arc;

#[cfg(feature = "dev-bu21023")]
use crate::bu21023::Bu21023;
use rsemu_core::host::input::{InputEvent, InputSink};

/// Delivers pointer events to a touch controller.
#[cfg(feature = "dev-bu21023")]
#[derive(Debug)]
pub struct TouchSink {
    panel: Arc<Bu21023>,
}

#[cfg(feature = "dev-bu21023")]
impl TouchSink {
    /// Drive `panel`.
    #[must_use]
    pub fn new(panel: Arc<Bu21023>) -> TouchSink {
        TouchSink { panel }
    }

    /// Drive the touch controller this build constructed, if it has one.
    #[must_use]
    pub fn open(hosts: &rsemu_core::hosts::HostObjects) -> Option<TouchSink> {
        capture::take(hosts).map(TouchSink::new)
    }
}

#[cfg(feature = "dev-bu21023")]
impl InputSink for TouchSink {
    fn deliver(&self, event: InputEvent) {
        let InputEvent::Pointer { x, y, buttons } = event else {
            return;
        };
        self.panel.touch(x, y, buttons & 1 != 0);
    }
}

/// Finding the touch controller a build constructed.
#[cfg(feature = "dev-bu21023")]
pub mod capture {
    use alloc::sync::Arc;

    use crate::bu21023::{Bu21023, CLASS};
    use rsemu_core::error::Result;
    use rsemu_core::hosts::{Captured, HostKind, HostObjects};
    use rsemu_core::machine::BuildOptions;

    /// Replace `rohm.bu21023`'s constructor in `options` with one that keeps a
    /// handle.
    ///
    /// Installed unconditionally, like the mouse's: the interception builds
    /// the same device from the same properties, so whether a frontend is
    /// listening cannot change the machine.
    ///
    /// # Errors
    ///
    /// [`rsemu_core::Error::Config`] if something else has already claimed this
    /// build's capture table for this class.
    pub fn install(options: &mut BuildOptions) -> Result<()> {
        let seen: Arc<Captured<Bu21023>> =
            options
                .realize
                .hosts
                .open(HostKind::CAPTURE, CLASS.name, Captured::new)?;
        options.bindings.replace(CLASS.name, move |props| {
            let panel = Arc::new(Bu21023::new(props)?);
            seen.push(&panel);
            Ok(panel)
        });
        Ok(())
    }

    /// The touch controller this build constructed, the most recent one if
    /// there are several.
    #[must_use]
    pub fn take(hosts: &HostObjects) -> Option<Arc<Bu21023>> {
        hosts
            .get::<Captured<Bu21023>>(HostKind::CAPTURE, CLASS.name)
            .ok()
            .flatten()?
            .take()
    }
}

/// Delivers pointer events to an FT6x06's touch port, as finger 0.
///
/// Pressing the left button puts the finger down at the pointer, moving with
/// it held moves the finger, and letting go lifts it there. A move with the
/// button up is hovering, which a capacitive panel does not see.
#[cfg(feature = "dev-ft6x06")]
#[derive(Debug)]
pub struct PanelSink {
    panel: alloc::sync::Arc<crate::ft6x06::Panel>,
}

#[cfg(feature = "dev-ft6x06")]
impl PanelSink {
    /// Drive `panel`.
    #[must_use]
    pub fn new(panel: alloc::sync::Arc<crate::ft6x06::Panel>) -> PanelSink {
        PanelSink { panel }
    }

    /// Drive the first touch port this build opened, if it has one.
    #[must_use]
    pub fn open(hosts: &rsemu_core::hosts::HostObjects) -> Option<PanelSink> {
        use crate::ft6x06::touch;
        let name = touch::names(hosts).into_iter().next()?;
        let panel = touch::get(hosts, &name).ok().flatten()?;
        Some(PanelSink::new(panel))
    }
}

#[cfg(feature = "dev-ft6x06")]
impl InputSink for PanelSink {
    fn deliver(&self, event: InputEvent) {
        let InputEvent::Pointer { x, y, buttons } = event else {
            return;
        };
        // A framebuffer is far smaller than 65536 pixels a side; anything
        // bigger is clamped to the panel's span by the transform anyway.
        let x = u16::try_from(x).unwrap_or(u16::MAX);
        let y = u16::try_from(y).unwrap_or(u16::MAX);
        self.panel.set(0, buttons & 1 != 0, x, y);
    }
}

/// Delivers pointer events to a GT911's touch port, as finger 0, exactly as
/// [`PanelSink`] does an FT6x06's.
#[cfg(feature = "dev-gt911")]
#[derive(Debug)]
pub struct Gt911Sink {
    panel: alloc::sync::Arc<crate::gt911::Panel>,
}

#[cfg(feature = "dev-gt911")]
impl Gt911Sink {
    /// Drive `panel`.
    #[must_use]
    pub fn new(panel: alloc::sync::Arc<crate::gt911::Panel>) -> Gt911Sink {
        Gt911Sink { panel }
    }

    /// Drive the first GT911 touch port this build opened, if it has one.
    #[must_use]
    pub fn open(hosts: &rsemu_core::hosts::HostObjects) -> Option<Gt911Sink> {
        use crate::gt911::touch;
        let name = touch::names(hosts).into_iter().next()?;
        let panel = touch::get(hosts, &name).ok().flatten()?;
        Some(Gt911Sink::new(panel))
    }
}

#[cfg(feature = "dev-gt911")]
impl InputSink for Gt911Sink {
    fn deliver(&self, event: InputEvent) {
        let InputEvent::Pointer { x, y, buttons } = event else {
            return;
        };
        let x = u16::try_from(x).unwrap_or(u16::MAX);
        let y = u16::try_from(y).unwrap_or(u16::MAX);
        self.panel.set(0, buttons & 1 != 0, x, y);
    }
}

/// Delivers pointer events to a CST3xx's touch port, as finger 0, exactly as
/// [`PanelSink`] does an FT6x06's.
#[cfg(feature = "dev-cst3xx")]
#[derive(Debug)]
pub struct Cst3xxSink {
    panel: alloc::sync::Arc<crate::cst3xx::Panel>,
}

#[cfg(feature = "dev-cst3xx")]
impl Cst3xxSink {
    /// Drive `panel`.
    #[must_use]
    pub fn new(panel: alloc::sync::Arc<crate::cst3xx::Panel>) -> Cst3xxSink {
        Cst3xxSink { panel }
    }

    /// Drive the first CST3xx touch port this build opened, if it has one.
    #[must_use]
    pub fn open(hosts: &rsemu_core::hosts::HostObjects) -> Option<Cst3xxSink> {
        use crate::cst3xx::touch;
        let name = touch::names(hosts).into_iter().next()?;
        let panel = touch::get(hosts, &name).ok().flatten()?;
        Some(Cst3xxSink::new(panel))
    }
}

#[cfg(feature = "dev-cst3xx")]
impl InputSink for Cst3xxSink {
    fn deliver(&self, event: InputEvent) {
        let InputEvent::Pointer { x, y, buttons } = event else {
            return;
        };
        let x = u16::try_from(x).unwrap_or(u16::MAX);
        let y = u16::try_from(y).unwrap_or(u16::MAX);
        self.panel.set(0, buttons & 1 != 0, x, y);
    }
}

/// Delivers pointer events to the single contact on a CST816S/T/D panel.
#[cfg(feature = "dev-cst816s")]
#[derive(Debug)]
pub struct Cst816sSink {
    panel: alloc::sync::Arc<crate::cst816s::Panel>,
}

#[cfg(feature = "dev-cst816s")]
impl Cst816sSink {
    /// Drive `panel`.
    #[must_use]
    pub fn new(panel: alloc::sync::Arc<crate::cst816s::Panel>) -> Cst816sSink {
        Cst816sSink { panel }
    }

    /// Drive the first CST816S touch port this build opened, if it has one.
    #[must_use]
    pub fn open(hosts: &rsemu_core::hosts::HostObjects) -> Option<Cst816sSink> {
        use crate::cst816s::touch;
        let name = touch::names(hosts).into_iter().next()?;
        let panel = touch::get(hosts, &name).ok().flatten()?;
        Some(Cst816sSink::new(panel))
    }
}

#[cfg(feature = "dev-cst816s")]
impl InputSink for Cst816sSink {
    fn deliver(&self, event: InputEvent) {
        let InputEvent::Pointer { x, y, buttons } = event else {
            return;
        };
        let x = u16::try_from(x).unwrap_or(u16::MAX);
        let y = u16::try_from(y).unwrap_or(u16::MAX);
        self.panel.set(0, buttons & 1 != 0, x, y);
    }
}

/// The [`InputHook`](rsemu_core::host::input::InputHook) for a BU21023 resistive touch screen: how a
/// frontend finds this sink without naming the family.
#[cfg(feature = "dev-bu21023")]
pub const TOUCH_HOOK: rsemu_core::host::input::InputHook = rsemu_core::host::input::InputHook::new(
    "touch.bu21023",
    rsemu_core::host::input::InputHook::TOUCH,
    open_touch_hook,
)
.with_install(capture::install);

/// [`TOUCH_HOOK`]'s `open`.
#[cfg(feature = "dev-bu21023")]
fn open_touch_hook(
    hosts: &rsemu_core::hosts::HostObjects,
) -> Option<alloc::sync::Arc<dyn rsemu_core::host::input::InputSink>> {
    TouchSink::open(hosts).map(|s| {
        alloc::sync::Arc::new(s) as alloc::sync::Arc<dyn rsemu_core::host::input::InputSink>
    })
}

/// The [`InputHook`](rsemu_core::host::input::InputHook) for an FT6x06 capacitive touch panel: how a
/// frontend finds this sink without naming the family.
#[cfg(feature = "dev-ft6x06")]
pub const PANEL_HOOK: rsemu_core::host::input::InputHook = rsemu_core::host::input::InputHook::new(
    "touch.ft6x06",
    rsemu_core::host::input::InputHook::TOUCH,
    open_panel_hook,
);

/// [`PANEL_HOOK`]'s `open`.
#[cfg(feature = "dev-ft6x06")]
fn open_panel_hook(
    hosts: &rsemu_core::hosts::HostObjects,
) -> Option<alloc::sync::Arc<dyn rsemu_core::host::input::InputSink>> {
    PanelSink::open(hosts).map(|s| {
        alloc::sync::Arc::new(s) as alloc::sync::Arc<dyn rsemu_core::host::input::InputSink>
    })
}

/// The [`InputHook`](rsemu_core::host::input::InputHook) for a GT911 capacitive touch panel: how a
/// frontend finds this sink without naming the family.
#[cfg(feature = "dev-gt911")]
pub const GT911_HOOK: rsemu_core::host::input::InputHook = rsemu_core::host::input::InputHook::new(
    "touch.gt911",
    rsemu_core::host::input::InputHook::TOUCH,
    open_gt911_hook,
);

/// [`GT911_HOOK`]'s `open`.
#[cfg(feature = "dev-gt911")]
fn open_gt911_hook(
    hosts: &rsemu_core::hosts::HostObjects,
) -> Option<alloc::sync::Arc<dyn rsemu_core::host::input::InputSink>> {
    Gt911Sink::open(hosts).map(|s| {
        alloc::sync::Arc::new(s) as alloc::sync::Arc<dyn rsemu_core::host::input::InputSink>
    })
}

/// The [`InputHook`](rsemu_core::host::input::InputHook) for a CST3xx capacitive touch panel: how a
/// frontend finds this sink without naming the family.
#[cfg(feature = "dev-cst3xx")]
pub const CST3XX_HOOK: rsemu_core::host::input::InputHook = rsemu_core::host::input::InputHook::new(
    "touch.cst3xx",
    rsemu_core::host::input::InputHook::TOUCH,
    open_cst3xx_hook,
);

/// [`CST3XX_HOOK`]'s `open`.
#[cfg(feature = "dev-cst3xx")]
fn open_cst3xx_hook(
    hosts: &rsemu_core::hosts::HostObjects,
) -> Option<alloc::sync::Arc<dyn rsemu_core::host::input::InputSink>> {
    Cst3xxSink::open(hosts).map(|s| {
        alloc::sync::Arc::new(s) as alloc::sync::Arc<dyn rsemu_core::host::input::InputSink>
    })
}

/// The [`InputHook`](rsemu_core::host::input::InputHook) for a CST816S capacitive touch panel: how a
/// frontend finds this sink without naming the family.
#[cfg(feature = "dev-cst816s")]
pub const CST816S_HOOK: rsemu_core::host::input::InputHook =
    rsemu_core::host::input::InputHook::new(
        "touch.cst816s",
        rsemu_core::host::input::InputHook::TOUCH,
        open_cst816s_hook,
    );

/// [`CST816S_HOOK`]'s `open`.
#[cfg(feature = "dev-cst816s")]
fn open_cst816s_hook(
    hosts: &rsemu_core::hosts::HostObjects,
) -> Option<alloc::sync::Arc<dyn rsemu_core::host::input::InputSink>> {
    Cst816sSink::open(hosts).map(|s| {
        alloc::sync::Arc::new(s) as alloc::sync::Arc<dyn rsemu_core::host::input::InputSink>
    })
}

/// The pointer drives the single contact at the configured pressure.
#[cfg(feature = "dev-xpt2046")]
pub const XPT2046_HOOK: rsemu_core::host::input::InputHook =
    rsemu_core::host::input::InputHook::new(
        "touch.xpt2046",
        rsemu_core::host::input::InputHook::TOUCH,
        |hosts| {
            use crate::xpt2046::touch;
            let name = touch::names(hosts).into_iter().next()?;
            Some(touch::get(hosts, &name).ok()??)
        },
    );

#[cfg(feature = "dev-xpt2046")]
impl InputSink for crate::xpt2046::Panel {
    fn deliver(&self, event: InputEvent) {
        let InputEvent::Pointer { x, y, buttons } = event else {
            return;
        };
        if buttons & 1 != 0 {
            self.press(
                u16::try_from(x).unwrap_or(u16::MAX),
                u16::try_from(y).unwrap_or(u16::MAX),
            );
        } else {
            self.release();
        }
    }
}

#[cfg(all(test, feature = "dev-cst3xx"))]
mod cst3xx_tests {
    use super::*;
    use crate::cst3xx::touch;
    use rsemu_core::hosts::HostObjects;

    #[test]
    fn the_left_button_is_the_cst3xxs_finger() {
        let hosts = HostObjects::new();
        let panel = touch::open(&hosts, "touch").unwrap();
        let sink = Cst3xxSink::open(&hosts).expect("a CST3xx port is open");
        sink.deliver(InputEvent::Pointer {
            x: 3,
            y: 4,
            buttons: 1,
        });
        assert_eq!(panel.contact(0), Some((3, 4)));
        sink.deliver(InputEvent::Pointer {
            x: 3,
            y: 4,
            buttons: 0,
        });
        assert_eq!(panel.contact(0), None);
    }
}

#[cfg(all(test, feature = "dev-gt911"))]
mod gt911_tests {
    use super::*;
    use crate::gt911::touch;
    use rsemu_core::hosts::HostObjects;

    #[test]
    fn the_left_button_is_the_gt911s_finger() {
        let hosts = HostObjects::new();
        let panel = touch::open(&hosts, "touch").unwrap();
        let sink = Gt911Sink::open(&hosts).expect("a GT911 port is open");
        sink.deliver(InputEvent::Pointer {
            x: 3,
            y: 4,
            buttons: 1,
        });
        assert_eq!(panel.contact(0), Some((3, 4)));
        sink.deliver(InputEvent::Pointer {
            x: 3,
            y: 4,
            buttons: 0,
        });
        assert_eq!(panel.contact(0), None);
    }
}

#[cfg(all(test, feature = "dev-ft6x06"))]
mod tests {
    use super::*;
    use crate::ft6x06::touch;
    use rsemu_core::hosts::HostObjects;

    #[test]
    fn the_left_button_is_the_finger() {
        let hosts = HostObjects::new();
        let panel = touch::open(&hosts, "touch").unwrap();
        let sink = PanelSink::open(&hosts).expect("a touch port is open");
        sink.deliver(InputEvent::Pointer {
            x: 3,
            y: 4,
            buttons: 0,
        });
        assert_eq!(panel.contact(0), None, "hovering");
        sink.deliver(InputEvent::Pointer {
            x: 3,
            y: 4,
            buttons: 1,
        });
        assert_eq!(panel.contact(0), Some((3, 4)));
        sink.deliver(InputEvent::Pointer {
            x: 9,
            y: 4,
            buttons: 0,
        });
        assert_eq!(panel.contact(0), None, "lifted");
    }
}

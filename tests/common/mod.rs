//! Build the catalog of families these integration tests use.

use rsemu_core::machine::Catalog;

pub(crate) fn catalog() -> Catalog {
    let mut c = Catalog::new();
    #[cfg(any(
        feature = "dev-ft6x06",
        feature = "dev-bq27520",
        feature = "dev-xpt2046",
        feature = "dev-st8034"
    ))]
    rsemu_bus::register(&mut c).expect("the test families compose");
    rsemu_dev_periph::register(&mut c).expect("the test families compose");
    c
}

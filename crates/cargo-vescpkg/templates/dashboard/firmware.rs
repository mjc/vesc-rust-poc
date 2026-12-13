vescpkg_rs::vesc_app!(
    Package,
    state = crate::app::Dashboard,
    config = (settings, crate::app::Preferences),
    library
);

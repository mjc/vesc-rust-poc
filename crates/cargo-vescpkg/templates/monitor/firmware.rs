vescpkg_rs::vesc_app!(
    Package,
    state = crate::app::Monitor,
    config = (settings, crate::app::Preferences),
    library
);

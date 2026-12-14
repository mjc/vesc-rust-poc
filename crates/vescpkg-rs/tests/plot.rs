#![cfg(feature = "test-support")]
//! Integration coverage for plotting capability.

use vescpkg_rs::test_support::FirmwareTest;

#[test]
fn plot_forwards_named_graphs_and_checked_points() {
    let firmware = FirmwareTest::new();
    let mut plot = firmware.plot().init(c"SDK", c"demo").unwrap();
    let speed = plot.add_graph(c"speed").unwrap();
    let distance = plot.add_graph(c"distance").unwrap();
    let time = plot.add_graph(c"time").unwrap();

    assert_eq!(speed.index(), 0);
    assert_eq!(distance.index(), 1);
    assert_eq!(time.index(), 2);

    {
        let mut selected = plot.select_graph(speed).unwrap();
        selected
            .send_point(vescpkg_rs::FinitePlotPoint::try_new(1.0, 2.0).unwrap())
            .unwrap();
    }
    {
        let mut selected = plot.select_graph(distance).unwrap();
        selected
            .send_point(vescpkg_rs::FinitePlotPoint::try_new(3.0, 4.0).unwrap())
            .unwrap();
    }
    assert_eq!(
        firmware.plot_points().as_slice(),
        &[(0, 1.0, 2.0), (1, 3.0, 4.0)]
    );
}

#[test]
fn finite_plot_point_rejects_non_finite_coordinates() {
    assert!(vescpkg_rs::FinitePlotPoint::try_new(f32::NAN, 2.0).is_err());
    assert!(vescpkg_rs::FinitePlotPoint::try_new(1.0, f32::INFINITY).is_err());
    assert!(vescpkg_rs::FinitePlotPoint::try_new(f32::NEG_INFINITY, 2.0).is_err());
}

#[test]
fn plot_reports_unavailable_initialization() {
    let firmware = FirmwareTest::new();
    firmware.set_plot_available(false);

    assert_eq!(
        firmware.plot().init(c"SDK", c"demo").err(),
        Some(vescpkg_rs::PlotError::Unavailable)
    );
}

#[test]
fn initialized_plot_reports_unavailable_operations() {
    let firmware = FirmwareTest::new();
    let mut plot = firmware.plot().init(c"SDK", c"demo").unwrap();
    let speed = plot.add_graph(c"speed").unwrap();
    {
        let mut selected = plot.select_graph(speed).unwrap();
        firmware.set_plot_available(false);
        assert_eq!(
            selected.send_point(vescpkg_rs::FinitePlotPoint::try_new(1.0, 2.0).unwrap()),
            Err(vescpkg_rs::PlotError::Unavailable)
        );
    }
    assert_eq!(
        plot.select_graph(speed).err(),
        Some(vescpkg_rs::PlotError::Unavailable)
    );
    assert_eq!(
        plot.add_graph(c"distance").err(),
        Some(vescpkg_rs::PlotError::Unavailable)
    );
}

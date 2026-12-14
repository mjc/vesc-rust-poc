//! Checked firmware plotting helpers.

use core::ffi::CStr;

/// Failure returned by plotting operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum PlotError {
    /// The requested plotting slot is not available.
    Unavailable,
    /// A graph index or point value is invalid.
    InvalidValue,
}

impl_error!(PlotError {
    Unavailable => "firmware plotting is unavailable",
    InvalidValue => "plot value or graph index is invalid",
});

/// A graph index allocated by [`InitializedPlot::add_graph`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct GraphHandle(i32);

impl GraphHandle {
    /// Return the firmware graph index for this handle.
    #[must_use]
    pub const fn index(self) -> i32 {
        self.0
    }
}

/// A plot point whose coordinates are finite.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FinitePlotPoint {
    x: f32,
    y: f32,
}

impl FinitePlotPoint {
    /// Create a point if both coordinates are finite.
    ///
    /// # Errors
    ///
    /// Returns [`PlotError::InvalidValue`] if either coordinate is not finite.
    pub fn try_new(x: f32, y: f32) -> Result<Self, PlotError> {
        if !x.is_finite() || !y.is_finite() {
            return Err(PlotError::InvalidValue);
        }
        Ok(Self { x, y })
    }

    /// Return the horizontal coordinate.
    #[must_use]
    pub const fn x(self) -> f32 {
        self.x
    }

    /// Return the vertical coordinate.
    #[must_use]
    pub const fn y(self) -> f32 {
        self.y
    }
}

/// Optional firmware plotting capability before initialization.
#[derive(Debug)]
pub struct Plot {
    _private: (),
}

impl Plot {
    pub(crate) const fn new() -> Self {
        Self { _private: () }
    }

    /// Initialize a named plot and channel using NUL-terminated strings.
    ///
    /// This consumes the uninitialized capability and returns a value that can
    /// allocate and select graphs.
    ///
    /// # Errors
    ///
    /// Returns [`PlotError::Unavailable`] if the firmware plotting slot is not
    /// available.
    pub fn init(self, title: &CStr, channel: &CStr) -> Result<InitializedPlot, PlotError> {
        // SAFETY: `title` and `channel` are valid NUL-terminated C strings for this call.
        unsafe { crate::ffi::plot_init(title.as_ptr(), channel.as_ptr()) }
            .ok_or(PlotError::Unavailable)?;
        Ok(InitializedPlot {
            next_graph: Some(0),
        })
    }
}

/// Firmware plotting capability after successful initialization.
#[derive(Debug)]
pub struct InitializedPlot {
    next_graph: Option<i32>,
}

impl InitializedPlot {
    /// Add a named graph using a NUL-terminated string.
    ///
    /// # Errors
    ///
    /// Returns [`PlotError::Unavailable`] if the firmware plotting slot is not
    /// available, or [`PlotError::InvalidValue`] if the graph index space is
    /// exhausted.
    pub fn add_graph(&mut self, name: &CStr) -> Result<GraphHandle, PlotError> {
        let index = self.next_graph.ok_or(PlotError::InvalidValue)?;
        // SAFETY: `name` is a valid NUL-terminated C string for this call.
        unsafe { crate::ffi::plot_add_graph(name.as_ptr()) }.ok_or(PlotError::Unavailable)?;
        self.next_graph = index.checked_add(1);
        Ok(GraphHandle(index))
    }

    /// Select an allocated graph for point submission.
    ///
    /// The returned borrow keeps this plot exclusively borrowed until the
    /// selected graph is no longer used.
    ///
    /// # Errors
    ///
    /// Returns [`PlotError::Unavailable`] if the firmware plotting slot is not
    /// available.
    pub fn select_graph(&mut self, handle: GraphHandle) -> Result<SelectedGraph<'_>, PlotError> {
        // SAFETY: `handle` can only be constructed by successful graph allocation.
        unsafe { crate::ffi::plot_set_graph(handle.index()) }.ok_or(PlotError::Unavailable)?;
        Ok(SelectedGraph { _plot: self })
    }
}

/// Borrow of an initialized plot with a graph selected for point submission.
pub struct SelectedGraph<'a> {
    _plot: &'a mut InitializedPlot,
}

impl SelectedGraph<'_> {
    /// Send one finite point to the selected graph.
    ///
    /// # Errors
    ///
    /// Returns [`PlotError::Unavailable`] if the firmware plotting slot is not
    /// available.
    pub fn send_point(&mut self, point: FinitePlotPoint) -> Result<(), PlotError> {
        // SAFETY: `point` guarantees finite scalar coordinates.
        unsafe { crate::ffi::plot_send_points(point.x(), point.y()) }.ok_or(PlotError::Unavailable)
    }
}

impl crate::Firmware {
    /// Return the optional firmware plotting capability.
    #[must_use]
    pub fn plot(&self) -> Plot {
        Plot::new()
    }
}

#[cfg(all(feature = "test-support", not(test)))]
impl crate::test_support::FirmwareTest {
    /// Return the optional firmware plotting capability.
    #[must_use]
    pub fn plot(&self) -> Plot {
        Plot::new()
    }
}

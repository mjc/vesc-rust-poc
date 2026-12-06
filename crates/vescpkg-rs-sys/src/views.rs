/// Mutable application data buffer provided by firmware callbacks.
#[repr(transparent)]
#[derive(Debug, PartialEq)]
pub struct MutablePacket<'a>(pub &'a mut [u8]);

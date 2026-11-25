//! Recording writer and `.rpk` record format v1.
mod record;
mod session;
mod writer;

pub use record::{RecHeader, StreamWriter, MAGIC};
pub use session::{Session, SensorMeta, StreamMeta};
pub use writer::SessionWriter;

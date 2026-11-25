//! Recording writer and `.rpk` record format v1.
mod index;
mod reader;
mod record;
mod session;
mod writer;

pub use record::{RecHeader, StreamWriter, MAGIC};
pub use session::{Session, SensorMeta, StreamMeta};
pub use writer::SessionWriter;
pub use index::{build_index, load_or_build_index, IndexEntry};
pub use reader::{SessionReader, StreamReader};

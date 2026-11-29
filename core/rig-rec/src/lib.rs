//! Recording writer and `.rpk` record format v1.
mod index;
mod reader;
mod record;
mod session;
mod streams;
mod writer;

pub use record::{RecHeader, StreamWriter, MAGIC};
pub use session::{Session, SensorMeta, StreamMeta};
pub use writer::SessionWriter;
pub use index::{build_index, load_or_build_index, IndexEntry};
pub use reader::{load_hesai_correction, HESAI_CORRECTION_FILE, SessionReader, StreamReader};
pub use streams::{stream_by_kind, stream_by_name, StreamDef, KIND_HESAI, KIND_LIVOX_IMU, KIND_LIVOX_POINTS, KIND_SBG, KIND_ZED_FRAME, KIND_ZED_IMU, STREAMS};

#[derive(Debug, thiserror::Error, PartialEq, Eq)]
pub enum ProtoError {
    #[error("wrong packet length: {0}")]
    WrongLength(usize),
    #[error("bad block magic")]
    BadMagic,
    #[error("bad csv: {0}")]
    BadCsv(String),
    #[error("bad CRC")]
    BadCrc,
    #[error("truncated input")]
    Truncated,
}

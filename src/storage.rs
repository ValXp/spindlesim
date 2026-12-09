use std::fs::{File, OpenOptions};
use std::io::{self, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

pub const SECTOR_SIZE: usize = 512;

/// Cross-platform sparse file backing store for the simulated disk.
///
/// Unwritten regions remain sparse holes on NTFS, ext4, XFS, Btrfs, and APFS,
/// so a 30 GB virtual drive consumes near-zero host disk space until data is written.
pub struct SparseDisk {
    file: File,
    path: PathBuf,
    total_sectors: u64,
}

impl SparseDisk {
    pub fn open_or_create(path: impl AsRef<Path>, total_sectors: u64) -> io::Result<Self> {
        let path = path.as_ref().to_path_buf();
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent)?;
            }
        }

        let total_bytes = total_sectors
            .checked_mul(SECTOR_SIZE as u64)
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "disk size overflow"))?;

        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(&path)?;

        #[cfg(windows)]
        enable_windows_sparse(&file)?;

        let current_len = file.metadata()?.len();
        if current_len < total_bytes {
            file.set_len(total_bytes)?;
        }

        Ok(Self {
            file,
            path,
            total_sectors,
        })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn total_sectors(&self) -> u64 {
        self.total_sectors
    }

    pub fn total_bytes(&self) -> u64 {
        self.total_sectors * SECTOR_SIZE as u64
    }

    pub fn read_sectors(&mut self, lba: u64, buf: &mut [u8]) -> io::Result<()> {
        if !buf.len().is_multiple_of(SECTOR_SIZE) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "read buffer length must be a multiple of 512 bytes",
            ));
        }
        let sectors = (buf.len() / SECTOR_SIZE) as u64;
        self.check_bounds(lba, sectors)?;
        self.file.seek(SeekFrom::Start(lba * SECTOR_SIZE as u64))?;
        self.file.read_exact(buf)
    }

    pub fn write_sectors(&mut self, lba: u64, data: &[u8]) -> io::Result<()> {
        if !data.len().is_multiple_of(SECTOR_SIZE) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "write buffer length must be a multiple of 512 bytes",
            ));
        }
        let sectors = (data.len() / SECTOR_SIZE) as u64;
        self.check_bounds(lba, sectors)?;
        self.file.seek(SeekFrom::Start(lba * SECTOR_SIZE as u64))?;
        self.file.write_all(data)
    }

    pub fn sync(&mut self) -> io::Result<()> {
        self.file.sync_data()
    }

    fn check_bounds(&self, lba: u64, sectors: u64) -> io::Result<()> {
        let end = lba
            .checked_add(sectors)
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "LBA overflow"))?;
        if end > self.total_sectors {
            return Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                format!(
                    "LBA range {}..{} exceeds disk capacity {}",
                    lba, end, self.total_sectors
                ),
            ));
        }
        Ok(())
    }
}

#[cfg(windows)]
fn enable_windows_sparse(file: &File) -> io::Result<()> {
    use std::os::windows::io::AsRawHandle;

    const FSCTL_SET_SPARSE: u32 = 0x000900c4;
    extern "system" {
        fn DeviceIoControl(
            h_device: *mut std::ffi::c_void,
            dw_io_control_code: u32,
            lp_in_buffer: *mut std::ffi::c_void,
            n_in_buffer_size: u32,
            lp_out_buffer: *mut std::ffi::c_void,
            n_out_buffer_size: u32,
            lp_bytes_returned: *mut u32,
            lp_overlapped: *mut std::ffi::c_void,
        ) -> i32;
    }

    let mut bytes_returned: u32 = 0;
    let ok = unsafe {
        DeviceIoControl(
            file.as_raw_handle(),
            FSCTL_SET_SPARSE,
            std::ptr::null_mut(),
            0,
            std::ptr::null_mut(),
            0,
            &mut bytes_returned,
            std::ptr::null_mut(),
        )
    };
    if ok == 0 {
        // Non-NTFS volumes (e.g. exFAT) may not support FSCTL_SET_SPARSE; fall back cleanly.
        return Ok(());
    }
    Ok(())
}

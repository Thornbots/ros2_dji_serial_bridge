// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

use std::path::PathBuf;

use crate::Result;

pub fn prefix(package: &str) -> Result<PathBuf> {
    let paths = std::env::var_os("AMENT_PREFIX_PATH").unwrap_or_default();
    std::env::split_paths(&paths)
        .find(|prefix| {
            prefix
                .join("share/ament_index/resource_index/packages")
                .join(package)
                .exists()
        })
        .ok_or_else(|| {
            format!(
                "package '{package}' not found, searching: [{}]",
                paths.to_string_lossy()
            )
            .into()
        })
}

pub fn share(package: &str) -> Result<PathBuf> {
    Ok(prefix(package)?.join("share").join(package))
}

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

//! Messages to and from the bytes a bag holds, through the RMW as rosbag2 does.

use std::borrow::Cow;
use std::ffi::{c_int, c_void};

use rclrs as _;
use rosidl_runtime_rs::{Message, RmwMessage};

use crate::Result;

#[repr(C)]
struct Allocator {
    functions: [*const c_void; 4],
    state: *mut c_void,
}

#[repr(C)]
struct Buffer {
    data: *mut u8,
    length: usize,
    capacity: usize,
    allocator: Allocator,
}

#[link(name = "rcutils")]
#[link(name = "rmw_implementation")]
extern "C" {
    fn rcutils_get_default_allocator() -> Allocator;
    fn rcutils_uint8_array_fini(buffer: *mut Buffer) -> c_int;
    fn rmw_serialize(message: *const c_void, support: *const c_void, out: *mut Buffer) -> c_int;
    fn rmw_deserialize(data: *const Buffer, support: *const c_void, message: *mut c_void) -> c_int;
}

pub fn serialize<T: Message>(message: &T) -> Result<Vec<u8>> {
    let message = T::into_rmw_message(Cow::Borrowed(message));
    // SAFETY: the type support matches RmwMsg; the buffer starts empty, is only grown by its own
    // allocator, and is copied out before it is freed.
    unsafe {
        let mut buffer = Buffer {
            data: std::ptr::null_mut(),
            length: 0,
            capacity: 0,
            allocator: rcutils_get_default_allocator(),
        };
        let code = rmw_serialize(
            std::ptr::from_ref(message.as_ref()).cast(),
            T::RmwMsg::get_type_support(),
            &mut buffer,
        );
        let bytes = if code == 0 && !buffer.data.is_null() {
            std::slice::from_raw_parts(buffer.data, buffer.length).to_vec()
        } else {
            Vec::new()
        };
        rcutils_uint8_array_fini(&mut buffer);
        if code != 0 {
            return Err(format!("cannot serialize {}", T::RmwMsg::TYPE_NAME).into());
        }
        Ok(bytes)
    }
}

pub fn deserialize<T: Message>(bytes: &[u8]) -> Result<T> {
    let mut message = T::RmwMsg::default();
    // SAFETY: the type support matches RmwMsg, and the RMW only reads the borrowed buffer.
    let code = unsafe {
        let buffer = Buffer {
            data: bytes.as_ptr().cast_mut(),
            length: bytes.len(),
            capacity: bytes.len(),
            allocator: rcutils_get_default_allocator(),
        };
        rmw_deserialize(
            &buffer,
            T::RmwMsg::get_type_support(),
            std::ptr::from_mut(&mut message).cast(),
        )
    };
    if code != 0 {
        return Err(format!("cannot deserialize {}", T::RmwMsg::TYPE_NAME).into());
    }
    Ok(T::from_rmw_message(message))
}

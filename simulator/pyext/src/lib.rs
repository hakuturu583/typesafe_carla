//! `mini_carla._native`: mini-carla in the Python interpreter's process.
//!
//! * [`serve`] runs the simulator's command line (`mini_carla::cli`): the
//!   `mini-carla` command the wheel installs is a Python script that calls it,
//!   so the executable and the library are one build.
//! * [`Occlusion`] is a map's static background, read from a content pack's
//!   Autoware point cloud map (`mini_carla::occlusion`): the same one the
//!   simulator's `sensor.other.obstacle` does not see through, for a host --
//!   autoware_carla_scenario's route search -- to measure what a road user
//!   sees.
//!
//! Every call that takes long (serving, reading a point cloud, testing lines
//! of sight) runs with the GIL released.

use std::path::PathBuf;

use mini_carla::occlusion as occ;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

/// Runs the simulator with the command line `argv` (without the program
/// name): serves until the process is stopped, or returns the exit status of
/// a command that ends (`--help`, `--fetch-carla-maps`, `--dump-map`) or of
/// an error.
#[pyfunction]
fn serve(py: Python<'_>, argv: Vec<String>) -> i32 {
    py.detach(|| mini_carla::cli::main(argv))
}

/// A map's static background: its point cloud map as occupied voxels.
#[pyclass(module = "mini_carla._native", frozen)]
struct Occlusion {
    inner: occ::Occlusion,
}

#[pymethods]
impl Occlusion {
    /// The occlusion of the point cloud map read from `paths` (PCD files,
    /// `DATA ascii` or `binary`).
    #[staticmethod]
    fn from_files(py: Python<'_>, paths: Vec<PathBuf>) -> PyResult<Occlusion> {
        let inner = py
            .detach(|| occ::Occlusion::from_files(&paths))
            .map_err(PyValueError::new_err)?;
        Ok(Occlusion { inner })
    }

    /// The occlusion of a point cloud given as `(x, y, z)` points.
    #[staticmethod]
    fn from_points(py: Python<'_>, points: Vec<[f64; 3]>) -> Occlusion {
        let inner = py.detach(|| occ::Occlusion::from_points(&points));
        Occlusion { inner }
    }

    /// The ground under `(x, y)`, or `None` where the point cloud has none.
    fn ground_at(&self, x: f64, y: f64) -> Option<f64> {
        self.inner.ground_at(x, y)
    }

    /// Whether each of `targets` is seen from `eye`: no occupied voxel lies
    /// on the line between them.
    fn visible(&self, py: Python<'_>, eye: [f64; 3], targets: Vec<[f64; 3]>) -> Vec<bool> {
        py.detach(|| {
            targets
                .iter()
                .map(|&t| self.inner.visible(eye, t))
                .collect()
        })
    }

    /// How far from `start` towards `end` the line first meets an occupied
    /// voxel, or `None`.
    fn first_blocked(&self, start: [f64; 3], end: [f64; 3]) -> Option<f64> {
        self.inner.first_blocked(start, end)
    }

    fn __len__(&self) -> usize {
        self.inner.len()
    }

    fn __repr__(&self) -> String {
        format!("<Occlusion {} occupied voxels>", self.inner.len())
    }
}

/// The point cloud map of the content pack's Autoware map directory that
/// `path` is (the directory or a file in it), or `None` when it is not one.
#[pyfunction]
fn autoware_pointcloud(path: PathBuf) -> Option<PathBuf> {
    occ::autoware_pointcloud(&path)
}

#[pymodule]
fn _native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(serve, m)?)?;
    m.add_function(wrap_pyfunction!(autoware_pointcloud, m)?)?;
    m.add_class::<Occlusion>()?;
    m.add("ASSET_FILE", occ::ASSET_FILE)?;
    m.add("__version__", env!("CARGO_PKG_VERSION"))?;
    Ok(())
}

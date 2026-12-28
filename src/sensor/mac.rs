//! macOS: Apple's own multitouch driver, loaded at run time.
//!
//! Two streams come out of a Force Touch trackpad:
//!   * per contact: where each touch is and the grams assigned to it;
//!   * per frame: the total force on the whole plate and where its centre is.
//! The second does not depend on a touch being recognised and does not lose the force that falls
//! between contacts, so it is the better scale. It is undocumented, so every firm touch is used to
//! check it against the first, and it is dropped if the two do not match on this machine.
use super::{Contact, Force, Link};
use std::ffi::{c_char, c_int, c_void};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

#[repr(C)]
struct Touch {
    frame: c_int,
    timestamp: f64,
    id: c_int,
    state: c_int,
    finger: c_int,
    hand: c_int,
    x: f32,
    y: f32,
    vx: f32,
    vy: f32,
    total: f32,
    pressure: f32,
    angle: f32,
    major: f32,
    minor: f32,
    abs: [f32; 4],
    pad: [c_int; 2],
    density: f32,
}

#[repr(C)]
struct ForceCentroid {
    frame: c_int,
    timestamp: f64,
    x: f32,
    y: f32,
    x_mm: f32,
    y_mm: f32,
    force: f32,
}

type Device = *mut c_void;
type TouchFn = extern "C" fn(Device, *const Touch, c_int, f64, c_int);
type ForceFn = extern "C" fn(Device, *const ForceCentroid, *mut c_void);

/// Decides which stream to believe.
#[derive(Default)]
pub struct Fuse {
    contact_grams: f32,
    touching: bool,
    plate: f32,
    plate_seen: bool,
    agree: u32,
    disagree: u32,
}

impl Fuse {
    pub fn trusted(&self) -> bool {
        self.plate_seen && (self.disagree < 12 || self.agree > self.disagree)
    }
    pub fn on_contacts(&mut self, grams: f32, touching: bool) {
        self.contact_grams = grams;
        self.touching = touching;
        // Light touches are mostly noise, so they are not a fair comparison.
        if self.plate_seen && touching && grams > 25.0 {
            if (self.plate - grams).abs() <= (grams * 0.25).max(10.0) {
                self.agree = (self.agree + 1).min(600);
            } else {
                self.disagree = (self.disagree + 1).min(600);
            }
        }
    }
    fn describe(&self, touches: &str) -> String {
        format!("{:.1},{:.1},{},{touches}", self.plate, self.contact_grams, self.trusted())
    }
    pub fn on_plate(&mut self, force: f32) {
        self.plate = force;
        self.plate_seen = true;
    }
    pub fn grams(&self) -> f32 {
        if self.trusted() {
            // May rest below zero. The scale needs to see that, or the next object reads light.
            self.plate
        } else if self.touching {
            self.contact_grams.max(0.0)
        } else {
            0.0
        }
    }
}

struct State {
    link: Link,
    wake: Arc<dyn Fn() + Send + Sync>,
    fuse: Fuse,
    log: bool,
    /// The last frame's touches, for the session log.
    touches: String,
}
static STATE: OnceLock<Mutex<State>> = OnceLock::new();

extern "C" fn on_touch(_: Device, touches: *const Touch, n: c_int, _: f64, _: c_int) {
    let Some(m) = STATE.get() else { return };
    let Ok(mut st) = m.lock() else { return };
    let touches = if n > 0 && !touches.is_null() {
        unsafe { std::slice::from_raw_parts(touches, n as usize) }
    } else {
        &[]
    };
    // 3 = landing, 4 = touching. The other states are hovering or already gone.
    let down: Vec<&Touch> = touches.iter().filter(|t| t.state == 3 || t.state == 4).collect();
    // A contact that is still landing already carries part of the force, so sum every one.
    let grams: f32 = touches.iter().map(|t| t.pressure).filter(|p| p.is_finite()).sum();
    st.fuse.on_contacts(grams, !down.is_empty());
    if st.log {
        println!("touch  contacts={} grams={grams:.1}", down.len());
    }
    // id:state:x/y:grams:size
    st.touches = touches
        .iter()
        .map(|t| format!("{}:{}:{:.2}/{:.2}:{:.0}:{:.1}", t.id, t.state, t.x, 1.0 - t.y, t.pressure, t.major))
        .collect::<Vec<_>>()
        .join(" ");
    let total = st.fuse.grams();
    if let Ok(mut s) = st.link.lock() {
        s.detail = st.fuse.describe(&st.touches);
        // Fruit is often reported as hovering or lingering while it rests on the pad and carries
        // force, so everything in range counts. 0 is not tracked and 7 has left.
        s.contacts = touches
            .iter()
            .filter(|t| (1..=6).contains(&t.state) && t.pressure.is_finite())
            .map(|t| Contact { id: t.id, x: t.x, y: 1.0 - t.y, grams: t.pressure })
            .collect();
        if !st.fuse.trusted() {
            let w: f32 = down.iter().map(|t| t.pressure.max(0.01)).sum();
            s.centre = (!down.is_empty()).then(|| {
                let (x, y) = down.iter().fold((0.0, 0.0), |a, t| {
                    (a.0 + t.x * t.pressure.max(0.01), a.1 + (1.0 - t.y) * t.pressure.max(0.01))
                });
                (x / w, y / w)
            });
        }
        s.grams = total;
        // On macOS 27 MTDeviceSupportsForce can say no for a Force Touch
        // trackpad. A firm contact reporting tens of grams is stronger
        // evidence than that capability bit.
        if s.force == Force::No && grams > 25.0 {
            s.force = Force::Yes;
            s.facts = vec!["Force sensor: yes, contact frames report grams".into()];
        }
        s.last_frame = Some(Instant::now());
        s.frames += 1;
    }
    (st.wake)();
}

extern "C" fn on_force(_: Device, f: *const ForceCentroid, _: *mut c_void) {
    let (Some(m), false) = (STATE.get(), f.is_null()) else { return };
    let f = unsafe { &*f };
    let Ok(mut st) = m.lock() else { return };
    if !f.force.is_finite() {
        return;
    }
    st.fuse.on_plate(f.force);
    if st.log {
        println!("plate  force={:.1} centre={:.2},{:.2} trusted={}", f.force, f.x, f.y, st.fuse.trusted());
    }
    if st.fuse.trusted() {
        let total = st.fuse.grams();
        if let Ok(mut s) = st.link.lock() {
            s.grams = total;
            s.frames += 1;
            s.detail = st.fuse.describe(&st.touches);
            s.centre = (total > 2.0).then(|| (f.x.clamp(0.0, 1.0), 1.0 - f.y.clamp(0.0, 1.0)));
            s.last_frame = Some(Instant::now());
        }
        (st.wake)();
    }
}

struct Api {
    create_default: Option<unsafe extern "C" fn() -> Device>,
    create_list: Option<unsafe extern "C" fn() -> *const c_void>,
    array_count: Option<unsafe extern "C" fn(*const c_void) -> isize>,
    array_value: Option<unsafe extern "C" fn(*const c_void, isize) -> *const c_void>,
    is_built_in: Option<unsafe extern "C" fn(Device) -> bool>,
    start: unsafe extern "C" fn(Device, c_int) -> c_int,
    running: Option<unsafe extern "C" fn(Device) -> bool>,
    supports_force: Option<unsafe extern "C" fn(Device) -> bool>,
    on_touch: unsafe extern "C" fn(Device, TouchFn),
    on_force: Option<unsafe extern "C" fn(Device, ForceFn) -> bool>,
    surface: Option<unsafe extern "C" fn(Device, *mut c_int, *mut c_int) -> c_int>,
}

unsafe fn load() -> Option<Api> {
    let path = c"/System/Library/PrivateFrameworks/MultitouchSupport.framework/MultitouchSupport";
    let h = libc::dlopen(path.as_ptr() as *const c_char, libc::RTLD_LAZY);
    if h.is_null() {
        return None;
    }
    macro_rules! sym {
        ($n:literal) => {{
            let p = libc::dlsym(h, $n.as_ptr() as *const c_char);
            (!p.is_null()).then(|| std::mem::transmute(p))
        }};
    }
    // CFArray accessors live in CoreFoundation, which is already loaded by the
    // application, but resolve them explicitly so a missing symbol is not fatal.
    let cf = libc::dlopen(
        c"/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation".as_ptr()
            as *const c_char,
        libc::RTLD_LAZY,
    );
    macro_rules! cf_sym {
        ($n:literal) => {{
            if cf.is_null() {
                None
            } else {
                let p = libc::dlsym(cf, $n.as_ptr() as *const c_char);
                (!p.is_null()).then(|| std::mem::transmute(p))
            }
        }};
    }
    Some(Api {
        create_default: sym!(c"MTDeviceCreateDefault"),
        create_list: sym!(c"MTDeviceCreateList"),
        array_count: cf_sym!(c"CFArrayGetCount"),
        array_value: cf_sym!(c"CFArrayGetValueAtIndex"),
        is_built_in: sym!(c"MTDeviceIsBuiltIn"),
        start: sym!(c"MTDeviceStart")?,
        on_touch: sym!(c"MTRegisterContactFrameCallback")?,
        running: sym!(c"MTDeviceIsRunning"),
        supports_force: sym!(c"MTDeviceSupportsForce"),
        on_force: sym!(c"MTRegisterForceCentroidCallback"),
        surface: sym!(c"MTDeviceGetSensorSurfaceDimensions"),
    })
}

pub fn start(link: Link, wake: Arc<dyn Fn() + Send + Sync>) {
    let log = std::env::var_os("GRAMPAD_LOG").is_some();
    let _ = STATE.set(Mutex::new(State { link: link.clone(), wake: wake.clone(), fuse: Fuse::default(), log, touches: String::new() }));
    std::thread::spawn(move || unsafe {
        let fail = |force, fact: &str| {
            let mut s = link.lock().unwrap();
            s.force = force;
            s.facts = vec![fact.into()];
            drop(s);
            wake();
        };
        let Some(api) = load() else {
            return fail(Force::NoPad, "This version of macOS no longer lets apps open the trackpad driver.");
        };

        // macOS 27 can return a default device that never delivers contact
        // frames for the built-in trackpad. Enumerate every multitouch device
        // instead, as other macOS 27 trackpad tools do, and keep the CFArray
        // alive for the life of the process because it owns the device refs.
        let mut devices: Vec<Device> = Vec::new();
        if let (Some(create_list), Some(array_count), Some(array_value)) =
            (api.create_list, api.array_count, api.array_value)
        {
            let list = create_list();
            if !list.is_null() {
                for i in 0..array_count(list) {
                    let dev = array_value(list, i) as Device;
                    if !dev.is_null() && !devices.contains(&dev) {
                        devices.push(dev);
                    }
                }
            }
        }
        if devices.is_empty() {
            if let Some(create_default) = api.create_default {
                let dev = create_default();
                if !dev.is_null() {
                    devices.push(dev);
                }
            }
        }
        if devices.is_empty() {
            return fail(Force::NoPad, "No trackpad found. Connect one and it will show up here.");
        }

        #[derive(Clone, Copy)]
        struct Candidate {
            dev: Device,
            width: c_int,
            height: c_int,
            built_in: bool,
            force: bool,
        }
        let mut candidates: Vec<Candidate> = devices
            .into_iter()
            .map(|dev| {
                let (mut width, mut height) = (0, 0);
                if !api.surface.is_some_and(|f| f(dev, &mut width, &mut height) == 0) {
                    width = 0;
                    height = 0;
                }
                Candidate {
                    dev,
                    width,
                    height,
                    built_in: api.is_built_in.is_some_and(|f| f(dev)),
                    force: api.supports_force.is_some_and(|f| f(dev)),
                }
            })
            .collect();

        // A Magic Mouse and a Touch Bar are multitouch devices too. Prefer a
        // built-in or trackpad-sized landscape surface; if the driver gives
        // no dimensions, keep every device rather than guessing wrong.
        let sized: Vec<Candidate> = candidates
            .iter()
            .copied()
            .filter(|c| c.built_in || (c.width >= 8000 && c.height >= 5000 && c.width > c.height))
            .collect();
        if !sized.is_empty() {
            candidates = sized;
        }
        candidates.sort_by_key(|c| (!c.built_in, !c.force, -(c.width as i64 * c.height as i64)));

        let mut plate = false;
        for candidate in &candidates {
            (api.on_touch)(candidate.dev, on_touch);
            if candidate.force {
                plate |= api.on_force.is_some_and(|f| f(candidate.dev, on_force));
            }
            (api.start)(candidate.dev, 0);
            if log {
                println!(
                    "device built_in={} force={} surface={}x{} running={}",
                    candidate.built_in,
                    candidate.force,
                    candidate.width,
                    candidate.height,
                    api.running.is_some_and(|f| f(candidate.dev))
                );
            }
        }

        let best = candidates[0];
        let has_force = candidates.iter().any(|c| c.force);
        let mut facts = Vec::new();
        if best.width > 0 && best.height > 0 {
            facts.push(format!("Surface: {:.0} x {:.0} mm", best.width as f32 / 100.0, best.height as f32 / 100.0));
        }
        if has_force {
            facts.push("Force sensor: yes, the driver reports grams".into());
            facts.push("Click: made by a motor, the plate barely moves".into());
            if plate {
                facts.push("Whole-plate force: available".into());
            }
        } else {
            facts.push("Force sensor: none reported by the driver".into());
        }
        {
            let mut s = link.lock().unwrap();
            s.force = if has_force { Force::Yes } else { Force::No };
            s.facts = facts;
            if best.width > 0 && best.height > 0 {
                s.aspect = best.width as f32 / best.height as f32;
            }
        }
        wake();
        // The driver stops across sleep; bring every candidate back.
        loop {
            std::thread::sleep(Duration::from_secs(2));
            for candidate in &candidates {
                if api.running.is_some_and(|f| !f(candidate.dev)) {
                    (api.start)(candidate.dev, 0);
                }
            }
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn struct_layouts_match_the_driver() {
        assert_eq!(std::mem::offset_of!(Touch, pressure), 52);
        assert_eq!(std::mem::size_of::<Touch>(), 96);
        assert_eq!(std::mem::offset_of!(ForceCentroid, force), 32);
    }

    #[test]
    fn a_plate_in_other_units_is_dropped() {
        let mut f = Fuse::default();
        for _ in 0..50 {
            f.on_plate(500.0);
            f.on_contacts(100.0, true);
        }
        assert!(!f.trusted());
        assert_eq!(f.grams(), 100.0);
        f.on_contacts(0.0, false);
        assert_eq!(f.grams(), 0.0);
    }

    #[test]
    fn an_agreeing_plate_leads_and_works_without_a_touch() {
        let mut f = Fuse::default();
        // Values recorded from a real trackpad: plate, then the sum of its contacts.
        for (plate, contacts) in [(50.0, 51.0), (90.0, 87.0), (1.0, 0.0)] {
            f.on_plate(plate);
            f.on_contacts(contacts, true);
            assert_eq!(f.grams(), plate);
        }
        f.on_contacts(0.0, false);
        f.on_plate(63.0);
        assert_eq!(f.grams(), 63.0);
        f.on_plate(-4.0);
        assert_eq!(f.grams(), -4.0);
    }

    #[test]
    fn without_a_plate_the_contacts_are_used() {
        let mut f = Fuse::default();
        f.on_contacts(42.0, true);
        assert_eq!(f.grams(), 42.0);
    }
}

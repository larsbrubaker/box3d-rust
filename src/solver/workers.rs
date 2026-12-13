//! Persistent native worker pool per stepping thread. Each job owns disjoint
//! body states. Returning from the stage joins all jobs before constraint work.
#[cfg(not(target_arch = "wasm32"))]
thread_local! {
    static POOL: std::cell::RefCell<Option<rayon::ThreadPool>> = const { std::cell::RefCell::new(None) };
}

pub(crate) fn for_each<T: Send>(
    items: &mut [T],
    workers: i32,
    visit: impl Fn(usize, &mut T) + Sync,
) {
    #[cfg(not(target_arch = "wasm32"))]
    if workers > 1 && items.len() >= 128 {
        use rayon::prelude::*;
        let threads = workers as usize;
        let done = POOL.with(|slot| {
            let mut cached = slot.borrow_mut();
            if cached.as_ref().map(|p| p.current_num_threads()) != Some(threads) {
                *cached = rayon::ThreadPoolBuilder::new()
                    .num_threads(threads)
                    .build()
                    .ok();
            }
            cached.as_ref().map(|pool| {
                pool.install(|| {
                    items
                        .par_iter_mut()
                        .enumerate()
                        .with_min_len(32)
                        .for_each(|(i, item)| visit(i, item));
                })
            })
        });
        if done.is_some() {
            return;
        }
    }
    let _ = workers;
    for (i, item) in items.iter_mut().enumerate() {
        visit(i, item);
    }
}

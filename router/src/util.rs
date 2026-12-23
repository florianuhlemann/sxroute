//! Fast hash without extra crates, union-find.

#[derive(Default, Clone, Copy)]
pub(crate) struct Fx(pub(crate) u64);
impl std::hash::Hasher for Fx {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, b: &[u8]) {
        for &x in b {
            self.write_u64(x as u64);
        }
    }
    fn write_u32(&mut self, x: u32) {
        self.write_u64(x as u64)
    }
    fn write_usize(&mut self, x: usize) {
        self.write_u64(x as u64)
    }
    fn write_u64(&mut self, x: u64) {
        self.0 = (self.0.rotate_left(5) ^ x).wrapping_mul(0x517c_c1b7_2722_0a95);
    }
}
pub(crate) type FxB = std::hash::BuildHasherDefault<Fx>;
pub(crate) type FxMap<K, V> = std::collections::HashMap<K, V, FxB>;
pub(crate) type FxSet<K> = std::collections::HashSet<K, FxB>;

/// union-find
pub(crate) struct Groups(pub(crate) Vec<usize>);
impl Groups {
    pub(crate) fn new(n: usize) -> Groups {
        Groups((0..n).collect())
    }
    pub(crate) fn find(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }
    pub(crate) fn join(&mut self, a: usize, b: usize) {
        let (x, y) = (self.find(a), self.find(b));
        self.0[x] = y;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn groups_join() {
        let mut g = Groups::new(5);
        g.join(0, 1);
        g.join(3, 4);
        g.join(1, 4);
        assert_eq!(g.find(0), g.find(3));
        assert_ne!(g.find(0), g.find(2));
    }
}

//! Bag-of-words place recognition over feature descriptors.
//!
//! A hierarchical k-means vocabulary tree quantizes descriptors (for example
//! FPFH) into visual words. A frame becomes a sparse, tf-idf weighted and
//! L1-normalized bag-of-words vector; vectors are compared with several norms
//! and a small database answers nearest-place queries. A direct index maps each
//! word back to the feature indices that produced it. Hand-rolled on `std`;
//! the vocabulary is built from training descriptors, no external data file.

use std::collections::BTreeMap;

/// Sparse bag-of-words vector: word id to normalized weight.
pub type BowVector = BTreeMap<u32, f32>;

/// Direct index: word id to the feature indices quantized to that word.
pub type DirectIndex = BTreeMap<u32, Vec<usize>>;

/// Distance norm between two bag-of-words vectors. Lower is more similar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Score {
    /// Half the L1 distance, in `[0, 1]` for normalized vectors.
    L1,
    /// Euclidean distance.
    L2,
    /// Symmetric Kullback-Leibler divergence (smoothed).
    Kl,
    /// Chi-square distance.
    ChiSquare,
    /// Bhattacharyya distance (smoothed).
    Bhattacharyya,
}

#[derive(Clone)]
struct Node {
    center: Vec<f32>,
    children: Vec<usize>,
    word: Option<u32>,
}

/// Hierarchical k-means vocabulary tree.
#[derive(Clone)]
pub struct Vocabulary {
    nodes: Vec<Node>,
    word_weights: Vec<f32>,
    words: usize,
}

impl Vocabulary {
    /// Build a vocabulary by recursively clustering `features` into `k` branches
    /// per level for `depth` levels. Leaves become words weighted by smoothed
    /// inverse document frequency over the training set.
    pub fn create(features: &[Vec<f32>], k: usize, depth: usize) -> Vocabulary {
        let mut v = Vocabulary { nodes: Vec::new(), word_weights: Vec::new(), words: 0 };
        if features.is_empty() {
            v.nodes.push(Node { center: Vec::new(), children: Vec::new(), word: Some(0) });
            v.words = 1;
            v.word_weights = vec![1.0];
            return v;
        }
        let k = k.max(2);
        v.build(features, k, depth);
        v.word_weights = vec![1.0; v.words];
        v.compute_weights(features);
        v
    }

    /// Number of visual words (tree leaves).
    pub fn words(&self) -> usize {
        self.words
    }

    /// Quantize a frame's descriptors into a normalized bag-of-words vector.
    pub fn transform(&self, features: &[Vec<f32>]) -> BowVector {
        self.transform_indexed(features).0
    }

    /// Like [`Vocabulary::transform`], also returning the direct index.
    pub fn transform_indexed(&self, features: &[Vec<f32>]) -> (BowVector, DirectIndex) {
        let mut counts: BTreeMap<u32, f32> = BTreeMap::new();
        let mut index: DirectIndex = BTreeMap::new();
        for (i, f) in features.iter().enumerate() {
            let w = self.descend(f);
            *counts.entry(w).or_insert(0.0) += 1.0;
            index.entry(w).or_default().push(i);
        }
        let n = features.len().max(1) as f32;
        let mut v = BowVector::new();
        let mut total = 0.0f32;
        for (w, c) in counts {
            let val = (c / n) * self.word_weights[w as usize];
            total += val;
            v.insert(w, val);
        }
        if total > 0.0 {
            for val in v.values_mut() {
                *val /= total;
            }
        }
        (v, index)
    }

    fn build(&mut self, data: &[Vec<f32>], k: usize, depth: usize) -> usize {
        let idx = self.nodes.len();
        self.nodes.push(Node { center: mean(data), children: Vec::new(), word: None });
        if depth == 0 || data.len() <= k {
            let w = self.words;
            self.words += 1;
            self.nodes[idx].word = Some(w as u32);
            return idx;
        }
        let (centers, assign) = kmeans(data, k, 12);
        let mut children = Vec::new();
        for c in 0..centers.len() {
            let subset: Vec<Vec<f32>> = data
                .iter()
                .enumerate()
                .filter(|(i, _)| assign[*i] == c)
                .map(|(_, d)| d.clone())
                .collect();
            if subset.is_empty() {
                continue;
            }
            let child = self.build(&subset, k, depth - 1);
            children.push(child);
        }
        if children.is_empty() {
            let w = self.words;
            self.words += 1;
            self.nodes[idx].word = Some(w as u32);
        } else {
            self.nodes[idx].children = children;
        }
        idx
    }

    fn compute_weights(&mut self, features: &[Vec<f32>]) {
        let n = features.len() as f32;
        let mut counts = vec![0usize; self.words];
        for f in features {
            counts[self.descend(f) as usize] += 1;
        }
        for w in 0..self.words {
            let c = counts[w].max(1) as f32;
            self.word_weights[w] = 1.0 + (n / c).ln().max(0.0);
        }
    }

    fn descend(&self, f: &[f32]) -> u32 {
        let mut idx = 0;
        loop {
            let node = &self.nodes[idx];
            if let Some(w) = node.word {
                return w;
            }
            if node.children.is_empty() {
                return 0;
            }
            let mut best = node.children[0];
            let mut bd = f32::INFINITY;
            for &c in &node.children {
                let d = dist2(f, &self.nodes[c].center);
                if d < bd {
                    bd = d;
                    best = c;
                }
            }
            idx = best;
        }
    }
}

/// A searchable collection of bag-of-words vectors over one vocabulary.
pub struct Database {
    vocab: Vocabulary,
    entries: Vec<BowVector>,
}

/// A query hit: entry id and its distance to the query (lower is closer).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Match {
    /// Entry id returned by [`Database::add`].
    pub id: usize,
    /// Distance under the chosen norm.
    pub score: f32,
}

impl Database {
    /// New empty database over `vocab`.
    pub fn new(vocab: Vocabulary) -> Self {
        Database { vocab, entries: Vec::new() }
    }

    /// The vocabulary this database quantizes with.
    pub fn vocabulary(&self) -> &Vocabulary {
        &self.vocab
    }

    /// Number of stored entries.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Whether the database holds no entry.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Quantize and store a frame's descriptors, returning its entry id.
    pub fn add(&mut self, features: &[Vec<f32>]) -> usize {
        let v = self.vocab.transform(features);
        self.entries.push(v);
        self.entries.len() - 1
    }

    /// Return up to `max` closest entries to the query frame, nearest first.
    pub fn query(&self, features: &[Vec<f32>], max: usize, method: Score) -> Vec<Match> {
        let q = self.vocab.transform(features);
        let mut hits: Vec<Match> = self
            .entries
            .iter()
            .enumerate()
            .map(|(id, v)| Match { id, score: score(&q, v, method) })
            .collect();
        hits.sort_by(|a, b| a.score.partial_cmp(&b.score).unwrap_or(std::cmp::Ordering::Equal));
        hits.truncate(max);
        hits
    }
}

/// Distance between two bag-of-words vectors under `method`.
pub fn score(a: &BowVector, b: &BowVector, method: Score) -> f32 {
    if a.is_empty() && b.is_empty() {
        return 0.0;
    }
    let mut keys: Vec<u32> = a.keys().chain(b.keys()).copied().collect();
    keys.sort_unstable();
    keys.dedup();
    let eps = 1e-12f32;
    let mut acc = 0.0f32;
    for k in keys {
        let av = a.get(&k).copied().unwrap_or(0.0);
        let bv = b.get(&k).copied().unwrap_or(0.0);
        acc += match method {
            Score::L1 => (av - bv).abs(),
            Score::L2 => (av - bv) * (av - bv),
            Score::ChiSquare => {
                let d = av + bv;
                if d > 0.0 { (av - bv) * (av - bv) / d } else { 0.0 }
            }
            Score::Kl => {
                0.5 * (av * ((av + eps) / (bv + eps)).ln() + bv * ((bv + eps) / (av + eps)).ln())
            }
            Score::Bhattacharyya => (av * bv).sqrt(),
        };
    }
    match method {
        Score::L1 => 0.5 * acc,
        Score::L2 => acc.sqrt(),
        Score::Bhattacharyya => (1.0 - acc).max(0.0).sqrt(),
        _ => acc,
    }
}

fn dist2(a: &[f32], b: &[f32]) -> f32 {
    a.iter().zip(b).map(|(x, y)| (x - y) * (x - y)).sum()
}

fn mean(data: &[Vec<f32>]) -> Vec<f32> {
    let dim = data[0].len();
    let mut m = vec![0.0f32; dim];
    for d in data {
        for i in 0..dim {
            m[i] += d[i];
        }
    }
    let n = data.len() as f32;
    for v in &mut m {
        *v /= n;
    }
    m
}

/// Lloyd k-means with farthest-point initialization. Returns centers and the
/// assignment of each input row to a center index.
fn kmeans(data: &[Vec<f32>], k: usize, iters: usize) -> (Vec<Vec<f32>>, Vec<usize>) {
    let n = data.len();
    let kk = k.min(n).max(1);
    let mut centers = vec![data[0].clone()];
    while centers.len() < kk {
        let mut best = 0;
        let mut bestd = -1.0f32;
        for i in 0..n {
            let d = centers.iter().map(|c| dist2(&data[i], c)).fold(f32::INFINITY, f32::min);
            if d > bestd {
                bestd = d;
                best = i;
            }
        }
        centers.push(data[best].clone());
    }
    let mut assign = vec![0usize; n];
    let dim = data[0].len();
    for _ in 0..iters {
        let mut changed = false;
        for i in 0..n {
            let mut bc = 0;
            let mut bd = f32::INFINITY;
            for (c, center) in centers.iter().enumerate() {
                let d = dist2(&data[i], center);
                if d < bd {
                    bd = d;
                    bc = c;
                }
            }
            if assign[i] != bc {
                changed = true;
                assign[i] = bc;
            }
        }
        let mut sums = vec![vec![0.0f32; dim]; kk];
        let mut counts = vec![0usize; kk];
        for i in 0..n {
            counts[assign[i]] += 1;
            for d in 0..dim {
                sums[assign[i]][d] += data[i][d];
            }
        }
        for c in 0..kk {
            if counts[c] > 0 {
                for d in 0..dim {
                    centers[c][d] = sums[c][d] / counts[c] as f32;
                }
            }
        }
        if !changed {
            break;
        }
    }
    (centers, assign)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cluster(cx: f32, cy: f32, n: usize) -> Vec<Vec<f32>> {
        (0..n).map(|j| vec![cx + j as f32 * 0.1, cy - j as f32 * 0.1]).collect()
    }

    fn training() -> Vec<Vec<f32>> {
        let mut f = cluster(0.0, 0.0, 6);
        f.extend(cluster(100.0, 0.0, 6));
        f.extend(cluster(0.0, 100.0, 6));
        f
    }

    #[test]
    fn vocabulary_clusters_and_transforms() {
        let v = Vocabulary::create(&training(), 3, 1);
        assert!(v.words() >= 2, "words {}", v.words());
        let bow = v.transform(&cluster(100.0, 0.0, 6));
        assert!(!bow.is_empty());
        let sum: f32 = bow.values().sum();
        assert!((sum - 1.0).abs() < 1e-4, "sum {sum}");
    }

    #[test]
    fn query_finds_nearest_place() {
        let v = Vocabulary::create(&training(), 3, 1);
        let mut db = Database::new(v);
        let a = db.add(&cluster(0.0, 0.0, 6));
        let b = db.add(&cluster(100.0, 0.0, 6));
        let c = db.add(&cluster(0.0, 100.0, 6));
        assert_eq!(db.len(), 3);
        let hits = db.query(&cluster(100.0, 0.0, 6), 1, Score::L1);
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].id, b);
        assert!(hits[0].score < 1e-3, "self distance {}", hits[0].score);
        let _ = (a, c);
    }

    #[test]
    fn scoring_identical_is_zero() {
        let v = Vocabulary::create(&training(), 3, 1);
        let bow = v.transform(&cluster(0.0, 100.0, 6));
        for m in [Score::L1, Score::L2, Score::Kl, Score::ChiSquare, Score::Bhattacharyya] {
            let d = score(&bow, &bow, m);
            assert!(d.abs() < 1e-4, "{m:?} self distance {d}");
        }
    }

    #[test]
    fn scoring_orders_similarity() {
        let v = Vocabulary::create(&training(), 3, 1);
        let q = v.transform(&cluster(0.0, 0.0, 6));
        let near = v.transform(&cluster(0.5, 0.5, 6));
        let far = v.transform(&cluster(100.0, 0.0, 6));
        for m in [Score::L1, Score::L2, Score::ChiSquare] {
            assert!(score(&q, &near, m) <= score(&q, &far, m), "{m:?} ordering");
        }
    }

    #[test]
    fn direct_index_covers_features() {
        let v = Vocabulary::create(&training(), 3, 1);
        let feats = cluster(100.0, 0.0, 6);
        let (bow, index) = v.transform_indexed(&feats);
        let total: usize = index.values().map(|x| x.len()).sum();
        assert_eq!(total, feats.len());
        for w in bow.keys() {
            assert!(index.contains_key(w));
        }
    }

    #[test]
    fn empty_input_is_safe() {
        let v = Vocabulary::create(&[], 3, 2);
        assert_eq!(v.words(), 1);
        assert!(v.transform(&[]).is_empty());
        let db = Database::new(v);
        assert!(db.is_empty());
        assert!(db.query(&[], 3, Score::L1).is_empty());
    }

    #[test]
    fn deeper_tree_has_more_words() {
        let shallow = Vocabulary::create(&training(), 3, 1);
        let deep = Vocabulary::create(&training(), 3, 3);
        assert!(deep.words() >= shallow.words());
    }
}

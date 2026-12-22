//! Scene object tree: a hierarchy of named, visibility-tagged items with an
//! active selection. Geometry payloads live elsewhere keyed by item id; this is
//! the organizational layer for multi-scan, align and measure workflows.

use std::collections::{HashMap, HashSet};

/// What an item represents in the scene.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ObjectKind {
    Group,
    Mesh,
    PointCloud,
}

/// One node in the object tree.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ObjectItem {
    pub id: u64,
    pub name: String,
    pub kind: ObjectKind,
    pub visible: bool,
    pub parent: Option<u64>,
}

/// A hierarchy of scene items with monotonic ids and an active selection.
#[derive(Debug, Clone, Default)]
pub struct ObjectTree {
    items: Vec<ObjectItem>,
    next_id: u64,
    active: Option<u64>,
}

impl ObjectTree {
    /// An empty tree.
    pub fn new() -> ObjectTree {
        ObjectTree::default()
    }

    /// Restores items with stable IDs and validates parent references.
    pub fn from_items(items: Vec<ObjectItem>) -> Result<Self, &'static str> {
        let parents: HashMap<_, _> = items.iter().map(|item| (item.id, item.parent)).collect();
        if parents.len() != items.len() {
            return Err("duplicate tree item");
        }
        let mut checked = HashSet::new();
        let mut path = HashSet::new();
        for item in &items {
            let mut cursor = Some(item.id);
            while let Some(id) = cursor {
                if checked.contains(&id) { break; }
                if !path.insert(id) { return Err("cyclic tree parent"); }
                cursor = *parents.get(&id).ok_or("missing tree parent")?;
            }
            checked.extend(path.drain());
        }
        let next_id = match parents.keys().max() {
            Some(id) => id.checked_add(1).ok_or("tree item ID out of range")?,
            None => 0,
        };
        Ok(Self { items, next_id, active: None })
    }

    pub fn items(&self) -> &[ObjectItem] {
        &self.items
    }

    /// Adds an item under `parent` (None for a root) and returns its new id.
    pub fn add(&mut self, name: impl Into<String>, kind: ObjectKind, parent: Option<u64>) -> u64 {
        self.try_add(name, kind, parent).expect("tree item IDs exhausted")
    }

    pub fn try_add(&mut self, name: impl Into<String>, kind: ObjectKind, parent: Option<u64>) -> Option<u64> {
        if let Some(pid) = parent {
            if !self.find(pid).is_some_and(|item| item.kind == ObjectKind::Group) {
                return None;
            }
        }
        let id = self.next_id;
        self.next_id = id.checked_add(1)?;
        self.items.push(ObjectItem { id, name: name.into(), kind, visible: true, parent });
        Some(id)
    }

    /// Number of items.
    pub fn len(&self) -> usize {
        self.items.len()
    }

    /// Whether the tree has no items.
    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    /// Looks up an item by id.
    pub fn find(&self, id: u64) -> Option<&ObjectItem> {
        self.items.iter().find(|i| i.id == id)
    }

    /// Mutable lookup by id.
    pub fn find_mut(&mut self, id: u64) -> Option<&mut ObjectItem> {
        self.items.iter_mut().find(|i| i.id == id)
    }

    /// Sets visibility; returns false if the id is unknown.
    pub fn set_visible(&mut self, id: u64, visible: bool) -> bool {
        match self.find_mut(id) {
            Some(i) => {
                i.visible = visible;
                true
            }
            None => false,
        }
    }

    /// Renames an item; returns false if the id is unknown.
    pub fn set_name(&mut self, id: u64, name: impl Into<String>) -> bool {
        match self.find_mut(id) {
            Some(i) => {
                i.name = name.into();
                true
            }
            None => false,
        }
    }

    /// Ids of all mesh items, in insertion order.
    pub fn mesh_items(&self) -> Vec<u64> {
        self.items.iter().filter(|i| i.kind == ObjectKind::Mesh).map(|i| i.id).collect()
    }

    /// Ids of direct children of `parent` (None gives the roots).
    pub fn children(&self, parent: Option<u64>) -> Vec<u64> {
        self.items.iter().filter(|i| i.parent == parent).map(|i| i.id).collect()
    }

    /// True if the supplied item or any of its ancestors is the given root.
    pub fn in_branch(&self, root: u64, mut cursor: Option<u64>) -> bool {
        for _ in 0..self.len() {
            let Some(id) = cursor else { break };
            if id == root { return true; }
            cursor = self.find(id).and_then(|item| item.parent);
        }
        false
    }

    /// Visibility inherited through every ancestor.
    pub fn branch_visible(&self, mut cursor: Option<u64>) -> bool {
        for _ in 0..self.len() {
            let Some(id) = cursor else { return true };
            let Some(item) = self.find(id).filter(|item| item.visible) else { return false };
            cursor = item.parent;
        }
        cursor.is_none()
    }

    pub fn can_move(&self, id: u64, parent: Option<u64>) -> bool {
        self.find(id).is_some_and(|item| item.parent != parent)
            && parent.is_none_or(|parent| self.find(parent).is_some())
            && !self.in_branch(id, parent)
    }

    pub fn move_to(&mut self, id: u64, parent: Option<u64>) {
        if self.can_move(id, parent) {
            self.find_mut(id).unwrap().parent = parent;
        }
    }

    /// Removes an item and promotes its direct children to its parent.
    pub fn dissolve(&mut self, id: u64) {
        let Some(item) = self.find(id) else { return };
        let parent = item.parent;
        for child in &mut self.items {
            if child.parent == Some(id) {
                child.parent = parent;
            }
        }
        self.remove(id);
    }

    /// Sets the active selection (None clears it).
    pub fn set_active(&mut self, id: Option<u64>) {
        self.active = id.filter(|&x| self.find(x).is_some());
    }

    /// The active selection, if any.
    pub fn active(&self) -> Option<u64> {
        self.active
    }

    /// Removes an item and all its descendants. Returns the number removed.
    /// Clears the active selection if it was removed.
    pub fn remove(&mut self, id: u64) -> usize {
        if self.find(id).is_none() {
            return 0;
        }
        let mut doomed = vec![id];
        let mut i = 0;
        while i < doomed.len() {
            let parent = doomed[i];
            for child in self.children(Some(parent)) {
                if !doomed.contains(&child) {
                    doomed.push(child);
                }
            }
            i += 1;
        }
        let before = self.items.len();
        self.items.retain(|it| !doomed.contains(&it.id));
        if let Some(a) = self.active {
            if doomed.contains(&a) {
                self.active = None;
            }
        }
        before - self.items.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn add_find_and_mesh_query() {
        let mut t = ObjectTree::new();
        let g = t.add("group", ObjectKind::Group, None);
        let m1 = t.add("scan1", ObjectKind::Mesh, Some(g));
        let p = t.add("cloud", ObjectKind::PointCloud, Some(g));
        let m2 = t.add("scan2", ObjectKind::Mesh, None);
        assert_eq!(t.len(), 4);
        assert_eq!(t.find(m1).unwrap().name, "scan1");
        assert_eq!(t.mesh_items(), vec![m1, m2]);
        assert_eq!(t.children(Some(g)), vec![m1, p]);
        assert_eq!(t.children(None), vec![g, m2]);
    }

    #[test]
    fn visibility_rename_and_active() {
        let mut t = ObjectTree::new();
        let a = t.add("a", ObjectKind::Mesh, None);
        assert!(t.set_visible(a, false));
        assert!(!t.find(a).unwrap().visible);
        assert!(t.set_name(a, "renamed"));
        assert_eq!(t.find(a).unwrap().name, "renamed");
        t.set_active(Some(a));
        assert_eq!(t.active(), Some(a));
        t.set_active(Some(999)); // unknown id is ignored
        assert_eq!(t.active(), None);
        assert!(!t.set_visible(999, true));
    }

    #[test]
    fn remove_takes_descendants_and_clears_active() {
        let mut t = ObjectTree::new();
        let g = t.add("g", ObjectKind::Group, None);
        let sub = t.add("sub", ObjectKind::Group, Some(g));
        let m = t.add("m", ObjectKind::Mesh, Some(sub));
        let other = t.add("other", ObjectKind::Mesh, None);
        t.set_active(Some(m));
        assert_eq!(t.remove(g), 3);
        assert_eq!(t.len(), 1);
        assert_eq!(t.active(), None);
        assert!(t.find(other).is_some());
        assert_eq!(t.remove(999), 0);
    }
}

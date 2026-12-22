//! Command-pattern undo/redo stack with a bounded history.
//!
//! A `Command` knows how to apply and revert one editing operation. The stack
//! runs commands, remembers them for undo, and keeps a redo branch that is
//! discarded whenever a new command is executed.

/// One reversible editing operation.
pub trait Command {
    /// Applies (or re-applies) the operation.
    fn redo(&mut self);
    /// Reverts the operation.
    fn undo(&mut self);
    /// Optional human-readable label for UI menus.
    fn label(&self) -> &str {
        ""
    }
}

/// Bounded undo/redo history over boxed commands.
pub struct CommandStack {
    undo: Vec<Box<dyn Command>>,
    redo: Vec<Box<dyn Command>>,
    limit: usize,
}

impl CommandStack {
    /// A stack keeping at most `limit` undoable commands (0 means unbounded).
    pub fn new(limit: usize) -> CommandStack {
        CommandStack { undo: Vec::new(), redo: Vec::new(), limit }
    }

    /// Changes the history limit, trimming the oldest entries if needed.
    pub fn set_limit(&mut self, limit: usize) {
        self.limit = limit;
        self.trim();
    }

    fn trim(&mut self) {
        if self.limit > 0 && self.undo.len() > self.limit {
            let excess = self.undo.len() - self.limit;
            self.undo.drain(0..excess);
        }
    }

    /// Runs a command and records it for undo, discarding any redo branch.
    pub fn execute(&mut self, mut cmd: Box<dyn Command>) {
        cmd.redo();
        self.undo.push(cmd);
        self.redo.clear();
        self.trim();
    }

    /// Reverts the most recent command; returns false if there is nothing to undo.
    pub fn undo(&mut self) -> bool {
        match self.undo.pop() {
            Some(mut cmd) => {
                cmd.undo();
                self.redo.push(cmd);
                true
            }
            None => false,
        }
    }

    /// Re-applies the most recently undone command; false if nothing to redo.
    pub fn redo(&mut self) -> bool {
        match self.redo.pop() {
            Some(mut cmd) => {
                cmd.redo();
                self.undo.push(cmd);
                true
            }
            None => false,
        }
    }

    /// Whether an undo is available.
    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    /// Whether a redo is available.
    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }

    /// Label of the command that would be undone, if any.
    pub fn undo_label(&self) -> Option<&str> {
        self.undo.last().map(|c| c.label())
    }

    /// Label of the command that would be redone, if any.
    pub fn redo_label(&self) -> Option<&str> {
        self.redo.last().map(|c| c.label())
    }

    /// Number of undoable commands.
    pub fn len(&self) -> usize {
        self.undo.len()
    }

    /// Whether the undo history is empty.
    pub fn is_empty(&self) -> bool {
        self.undo.is_empty()
    }

    /// Drops all history.
    pub fn clear(&mut self) {
        self.undo.clear();
        self.redo.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;
    use std::rc::Rc;

    struct Add {
        target: Rc<Cell<i32>>,
        amount: i32,
    }

    impl Command for Add {
        fn redo(&mut self) {
            self.target.set(self.target.get() + self.amount);
        }
        fn undo(&mut self) {
            self.target.set(self.target.get() - self.amount);
        }
        fn label(&self) -> &str {
            "add"
        }
    }

    fn add(target: &Rc<Cell<i32>>, amount: i32) -> Box<dyn Command> {
        Box::new(Add { target: target.clone(), amount })
    }

    #[test]
    fn execute_undo_redo() {
        let v = Rc::new(Cell::new(0));
        let mut s = CommandStack::new(0);
        s.execute(add(&v, 5));
        s.execute(add(&v, 3));
        assert_eq!(v.get(), 8);
        assert_eq!(s.undo_label(), Some("add"));
        assert!(s.undo());
        assert_eq!(v.get(), 5);
        assert!(s.can_redo());
        assert!(s.redo());
        assert_eq!(v.get(), 8);
        assert!(!s.can_redo());
    }

    #[test]
    fn new_execute_discards_redo() {
        let v = Rc::new(Cell::new(0));
        let mut s = CommandStack::new(0);
        s.execute(add(&v, 1));
        s.execute(add(&v, 2));
        s.undo();
        assert!(s.can_redo());
        s.execute(add(&v, 10));
        assert!(!s.can_redo());
        assert_eq!(v.get(), 11);
    }

    #[test]
    fn limit_trims_oldest() {
        let v = Rc::new(Cell::new(0));
        let mut s = CommandStack::new(2);
        for i in 1..=4 {
            s.execute(add(&v, i));
        }
        assert_eq!(s.len(), 2);
        assert_eq!(v.get(), 10);
        assert!(s.undo()); // reverts +4
        assert!(s.undo()); // reverts +3
        assert!(!s.can_undo());
        assert_eq!(v.get(), 3); // +1 and +2 remain applied
    }

    #[test]
    fn empty_stack_and_clear() {
        let mut s = CommandStack::new(0);
        assert!(!s.undo());
        assert!(!s.redo());
        assert!(s.is_empty());
        let v = Rc::new(Cell::new(0));
        s.execute(add(&v, 1));
        s.clear();
        assert!(s.is_empty());
        assert!(!s.can_redo());
    }
}

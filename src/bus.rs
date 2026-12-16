//! What the CPU core needs from the system around it.

pub trait Bus {
    /// Read a byte at a 24-bit address.
    fn r8(&mut self, a: u32) -> u8;
    /// Write a byte at a 24-bit address.
    fn w8(&mut self, a: u32, v: u8);
    /// The highest-priority interrupt request, as (vector, level), if any.
    fn pending_irq(&self) -> Option<(u8, u8)>;
    /// The CPU has taken an interrupt.
    fn irq_taken(&mut self, vector: u8);
}

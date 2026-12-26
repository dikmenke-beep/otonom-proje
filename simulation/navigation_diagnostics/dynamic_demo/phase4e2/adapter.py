"""Run the approved adapter with a Gazebo-enforced short control lease."""
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'phase4e1'))
import adapter as approved

original_loop = approved.Adapter.loop


def lease_loop(self):
    context, reason = original_loop(self)
    now = time.monotonic_ns()
    if context and not context['paused'] and now - getattr(self, 'last_lease', 0) >= 40_000_000:
        self.last_lease = now
        pending = self.folder / 'adapter-lease.pending'
        pending.write_text(f'{now} {context["sim"]:.9f}\n')
        pending.replace(self.folder / 'adapter-lease')
    return context, reason


if __name__ == '__main__':
    source = Path(approved.__file__).read_text()
    _, entry = source.split("if __name__=='__main__':", 1)
    from textwrap import dedent
    approved.Adapter.loop = lease_loop
    exec(compile(dedent(entry), approved.__file__, 'exec'), vars(approved))

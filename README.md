# pid-driven-development

An agent skill (superpowers format) that regulates how a coding agent **converges
on a spec** — borrowing the discipline of a PID feedback controller to stop
thrashing, panic-rewrites, wrong-direction pushes, and "almost passing = done."
It ships with the real thing: a production-grade PID controller library in
Python, Node.js, and Java.

## Why

Coding agents fail in predictable, loop-shaped ways: they stack fix on fix
without measuring (**integral windup**), rewrite working code when requirements
move (**derivative kick**), push harder in a direction that's making things worse
(**wrong sign**), and stop at "9 of 10 tests pass" (**steady-state offset**).
Those are the classic pathologies of an *unregulated feedback loop*. This skill
applies the century-old fix — measure the error, correct in proportion to it,
and refuse to keep integrating a correction that isn't working.

It is a **mental model, not an algorithm**: every PID term maps to a concrete,
verifiable coding behaviour with an explicit trigger (see `SKILL.md`). It hands
off to `systematic-debugging`, `test-driven-development`, and
`verification-before-completion` at the right moments rather than duplicating them.

## Structure

```
.
├── README.md
└── pid-driven-development/
    ├── SKILL.md                     # the skill (superpowers format)
    └── reference/
        ├── LIBRARY.md               # API reference for the library
        ├── python/                  # pid_controller.py + unittest suite + example
        ├── nodejs/                  # PIDController.js (ES6/JSDoc) + node:test + example
        └── java/                    # PIDController.java (Java 8) + runner + example
```

The library (`reference/`) implements anti-windup (clamped, pre-scaled integral),
derivative-kick suppression (derivative on measurement + low-pass filter), and
dynamic `dt` — identical behaviour across all three languages, verified by a
shared numeric parity vector.

## Verified

| Suite | Command | Status |
|---|---|---|
| Python (stdlib `unittest`) | `cd pid-driven-development/reference/python && python -m unittest -v` | ✅ 12/12 pass |
| Node.js (built-in `node:test`) | `cd pid-driven-development/reference/nodejs && node --test` | ✅ 10/10 pass |
| Java (no JUnit needed) | `cd pid-driven-development/reference/java && javac *.java && java PIDControllerTest` | Needs a JDK to run |

Python and Node.js produce **bit-for-bit identical** output on the parity vector.
The Java port embeds the same expected constants and matches by hand-traced
arithmetic; run it on any JDK to confirm.

## Install as a skill

Copy the `pid-driven-development/` folder into your agent's skills directory:

```bash
# Claude Code / Claude Desktop
cp -r pid-driven-development ~/.claude/skills/

# Windows (PowerShell)
Copy-Item -Recurse pid-driven-development "$env:USERPROFILE\.claude\skills\"
```

The agent loads it automatically when a task matches the `description` triggers
(non-converging fixes, repeated re-edits, mid-task requirement changes, the urge
to rewrite or thrash).

## Publish to GitHub

```bash
git init
git add .
git commit -m "pid-driven-development skill + tri-language PID reference library"
git branch -M main
git remote add origin git@github.com:<you>/pid-driven-development.git
git push -u origin main
```

## Use the library directly

See `pid-driven-development/reference/LIBRARY.md` for the full API and quickstarts.

## License

MIT (add a `LICENSE` file before publishing).

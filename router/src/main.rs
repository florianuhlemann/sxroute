//! sxroute: a grid router for printed circuit boards.
//!
//! Core design: net classes (width, clearance, priority), a uniform grid at about half the clearance, octilinear A*
//! (length + bend costs + via cost), vias as layer changes, negotiated rip-up (PathFinder: overlaps allowed
//! early, made more expensive every round), pull-tight afterwards. Style: shortest path, branches onto an
//! existing track preferably at 45 degrees (a T costs a 90-degree bend), generous clearance.
//!
//! JSON in on stdin, JSON out on stdout. Units mm.

// net, pad and layer numbers index several tables at once; an iterator over one of them would hide that
#![allow(clippy::needless_range_loop)]

mod board;
mod check;
mod finish;
mod geom;
mod input;
mod lengths;
mod negotiate;
mod output;
mod raster;
mod refine;
mod rules;
mod search;
mod stamp;
mod tighten;
mod util;

use board::*;
use input::*;
use std::io::Read;

const HELP: &str = "sxroute: a grid router for printed circuit boards
usage: sxroute < input.json > output.json
Reads the board as JSON on stdin and writes the routing as JSON on stdout, progress on stderr (see README.md).
  --version   print the version
exit codes: 0 done (pads may still be open, see `unrouted`), 2 the input is not usable, 3 above mem_limit";

/// the input is not usable: say why and stop
fn refuse(why: &str) -> ! {
    eprintln!("sxroute: {why}");
    std::process::exit(2)
}

fn main() {
    if let Some(a) = std::env::args().nth(1) {
        match a.as_str() {
            "--version" | "-V" => println!("sxroute {}", env!("SXROUTE_VERSION")),
            "--help" | "-h" => println!("{HELP}"),
            _ => refuse(&format!("unknown argument {a}\n{HELP}")),
        }
        return;
    }
    let t0 = std::time::Instant::now();
    util::listen_for_stop();
    let mut text = String::new();
    if let Err(e) = std::io::stdin().read_to_string(&mut text) {
        refuse(&format!("cannot read stdin: {e}"));
    }
    let inp: Input = serde_json::from_str(&text).unwrap_or_else(|e| refuse(&format!("input JSON: {e}")));
    if let Err(e) = inp.check() {
        refuse(&format!("input: {e}"));
    }
    if !inp.unknown.is_empty() {
        eprintln!("warning: unknown input field(s) ignored: {}", inp.unknown.keys().cloned().collect::<Vec<_>>().join(", "));
    }
    let mut r = Router::new(inp);
    let (mut routes, mut conflicts, mut iterations) = r.run();
    let swaps = if r.inp.swap_groups.is_empty() { Vec::new() } else { r.swap_pins(&text, &mut routes, &mut conflicts, &mut iterations) };
    let mut pairs = Vec::new();
    for pr in r.inp.pairs.clone() {
        let (lp, ln, bumps) = r.match_pair(&mut routes, &pr);
        pairs.push(PairOut {
            p: r.inp.nets[pr.p].name.clone(),
            n: r.inp.nets[pr.n].name.clone(),
            len_p: lp,
            len_n: ln,
            skew: (lp >= 0.0 && ln >= 0.0).then(|| (lp - ln).abs()),
            bumps,
        });
    }
    let lengths = r.match_lengths(&mut routes);
    r.stats.stopped = match (util::stop_asked(), r.halted()) {
        (true, _) => "signal",
        (_, true) => "time limit",
        _ => "",
    };
    r.report_split(&mut routes);
    r.stitch(&routes);
    r.widen(&mut routes);
    r.stats.hopeless = routes.iter().enumerate().map(|(n, rt)| rt.unrouted.len() - r.open_live(n, rt)).sum();
    if !r.inp.pairs.is_empty() || !lengths.is_empty() {
        conflicts = conflicts.max(r.conflicts(&routes).len());
    }
    if r.inp.verbose {
        for p in &pairs {
            eprintln!(
                "pair {} / {}: {:.3} / {:.3} mm, skew {}, {} bump(s)",
                p.p,
                p.n,
                p.len_p,
                p.len_n,
                p.skew.map_or("unknown (open)".into(), |s| format!("{s:.3} mm")),
                p.bumps
            );
        }
        eprintln!("stats: {}", serde_json::to_string(&r.stats).unwrap());
    }
    let mut out = r.output(&routes, pairs, lengths, &swaps);
    (out.conflicts, out.iterations) = (conflicts, iterations);
    out.millis = t0.elapsed().as_millis();
    println!("{}", serde_json::to_string(&out).unwrap());
}

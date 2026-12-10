// SPDX-License-Identifier: Apache-2.0
//! `vyges-pad` CLI — the IO pad ring over a `.odb`.
//!
//! It exposes the whole pad flow: `make-io-sites` builds the ring, `place-corners`, `place-pad`,
//! `place-pads` and `place-io-fill` populate it, `place-bondpad`, `make-io-bump-array`,
//! `assign-io-bump` and `remove-io-bump[-array]` handle bumps and bond pads,
//! `place-io-terminals` publishes the terminals, `connect-by-abutment` joins the ring, and
//! `rdl-route` routes the redistribution layer.
//!
//! The RING was shipped first and alone, deliberately: a ring whose geometry differs from the
//! reference's makes every later comparison meaningless, and one that agrees makes the rest
//! checkable a stage at a time. That ordering is why the measured claim below is strongest for
//! the ring -- it is the part with the most reference cases behind it, not the only part built.
//!
//! ⚠️ Correlation is NOT uniform across these commands. The ring and corner/pad placement are
//! measured against reference cases; the later stages are implemented and tested but have no
//! comparable upstream golden here yet. Do not read "implemented" as "correlated".
//!
//! Exit status: 0 rows created, 1 the design cannot carry a ring, 2 usage/read/write error.

use std::process::ExitCode;
use vyges_pad::clearance::Rect;
use vyges_opendb::Db;
use vyges_pad::{bumps, corner_placement, intersects, corner_row_names, make_rows, mirror_base, oriented_size,
    outline_of, place_in_row, refuse, snap_to_site, transform, Blocker, Offsets, Orient,
    Placement, Row, RowDir, RowGeom, Rotations, Shape, Site};
use vyges_pad::bump::{is_bump_master, Array, DEFAULT_PREFIX};
use vyges_pad::pads::{
    alignment_group, fits, group_positions, keep_flip, place_one, place_uniform, travel, Bump,
    BumpPad, Pad, Refused, Track,
};
use vyges_pad::fill::{fill_row, Filler, Unfilled};
use vyges_pad::rdl;
use vyges_pad::abut::{connect_by_abutment, special_sig_type, touching_terms, PadInst, Terminal};
use vyges_pad::bond::{bond_shape, is_bond_master, matching, pin_shape, place as bond_place};
use vyges_pad::assign::{assign, BumpTerm, Refused as AssignRefused};

/// A diagnostic as a structured event (`PAD-ERROR`, `vyges-events/1.0`) instead of a bare stderr
/// line; text after a blank line (the usage) stays plain help.
fn diag_line(msg: String) {
    let (head, help) = match msg.split_once("\n\n") {
        Some((h, rest)) => (h.to_string(), Some(rest.to_string())),
        None => (msg, None),
    };
    let text = head.strip_prefix("vyges-pad: ").unwrap_or(&head).to_string();
    vyges_events::emit(&vyges_events::Event::new("vyges-pad", vyges_events::Severity::Error, text).with_code("PAD-ERROR"));
    if let Some(h) = help {
        eprintln!("{h}");
    }
}

macro_rules! diag {
    ($($t:tt)*) => { diag_line(format!($($t)*)) };
}

/// The run's message lines (`[INFO PAD-nnnn] text`), written through the suite logger: each line
/// on stderr as it is logged, and an event under its code. One logger per process, as the
/// reference has one per session.
fn log_message(level: Level, id: u16, text: String) {
    use std::sync::{Mutex, OnceLock};
    use vyges_events::logger::Logger;
    static LOG: OnceLock<Mutex<Logger>> = OnceLock::new();
    let mut log = LOG.get_or_init(|| Mutex::new(Logger::new().events("vyges-pad"))).lock().unwrap_or_else(|e| e.into_inner());
    match level {
        Level::Info => log.info("PAD", id, text),
        Level::Warning => log.warn("PAD", id, text),
        // The run goes on to its own exit status; the logger's stop is not used.
        Level::Error => {
            let _ = log.error::<()>("PAD", id, text);
        }
        Level::Report => log.report(text),
    }
    for l in log.take_lines() {
        eprintln!("{l}");
    }
}

#[derive(Clone, Copy)]
enum Level {
    Info,
    Warning,
    Error,
    /// The text alone, no prefix (`logger_->report`).
    Report,
}

macro_rules! info {
    ($id:expr, $($t:tt)*) => { log_message(Level::Info, $id, format!($($t)*)) };
}

macro_rules! warning {
    ($id:expr, $($t:tt)*) => { log_message(Level::Warning, $id, format!($($t)*)) };
}


// ⚠️ The prefix here is the CLI GROUP this engine belongs to, and vyges-cli's MODULES
// registry is what actually decides it (`group: "physical"`). It read `vyges loom pad`
// for a release after the construction engines were split out of the loom suite, because
// nothing ties this string to that registry -- `vyges loom pad` is now REFUSED by the CLI,
// so the help was telling users a command that no longer runs. If the group ever moves,
// this string moves with it. Running the binary directly as `vyges-pad` always works and
// is group-independent.
const USAGE: &str = "\
vyges physical pad — IO pad and bump placement: the ring around the die, and what sits in it

USAGE:
  vyges physical pad make-fake-io-site <design.odb> --name N --width W --height H  (microns)
  vyges physical pad make-io-sites  <design.odb> --horizontal-site S --vertical-site S
                                --corner-site S --offset D [options]
  vyges physical pad place-corners  <design.odb> --master M [--ring-index N] [options]
  vyges physical pad place-pad      <design.odb> --row R --location D [--master M]
                                [--mirror] --inst NAME [options]
  vyges physical pad make-io-bump-array <design.odb> --bump M --origin 'X Y' --rows N
                                   --columns N --pitch 'DX [DY]' [--prefix P] [options]
  vyges physical pad place-pads <design.odb> --row R --insts 'A B C' [--mode M] [options]
  vyges physical pad place-io-fill <design.odb> --row R --masters 'A B C'
                              [--permit-overlaps 'M'] [options]
  vyges physical pad place-io-terminals <design.odb> --pins 'PATTERN...'
                                   [--allow-non-top-layer] [options]
  vyges physical pad rdl-route <design.odb> --layer L [--width W] [--spacing S]
                          [--allow45] [--grid-only] [options]
  vyges physical pad assign-io-bump <design.odb> --bump INST --net N
                               [--terminal INST/PIN] [--dont-route] [options]
  vyges physical pad connect-by-abutment <design.odb> [options]
  vyges physical pad place-bondpad <design.odb> --bond M --insts 'PATTERN...'
                               [--offset 'X Y'] [--rotation R] [--prefix P] [options]
  vyges physical pad remove-io-bump <design.odb> --inst NAME [options]
  vyges physical pad remove-io-bump-array <design.odb> --bump M [options]
  vyges physical pad --describe
  vyges physical pad --help

OPTIONS:
  --horizontal-site S    site tiling the LEFT and RIGHT rows (required)
  --vertical-site S      site tiling the BOTTOM and TOP rows (required)
  --corner-site S        site tiling the four corners (required)
  --offset D             inset from the die on every edge, in MICRONS (required)
  --rotation-horizontal R  rotation applied to the left/right rows (default R0)
  --rotation-vertical R    rotation applied to the bottom/top rows (default R0)
  --rotation-corner R      rotation applied to the corners (default R0)
  --ring-index N         suffix the row names with _N, for a design with several rings
  --master M             the cell to place
  --row R                the IO row to place into (place-pad)
  --location D           where along that row, in MICRONS (place-pad)
  --inst NAME            the instance to place or create (place-pad)
  --mirror               mirror the pad about the row
  --bump M               the bump master (make-io-bump-array)
  --origin 'X Y'         the lower-left bump, in MICRONS
  --rows N / --columns N the shape of the array
  --pitch 'DX [DY]'      spacing in MICRONS; one value means both axes
  --prefix P             instance name prefix (default BUMP_)
  --insts 'A B C'        the pads to spread along a row (place-pads)
  --mode M               uniform | linear | bump_aligned | placer | default
  --out-odb FILE         write the database here (default: IN PLACE, over the input)
  --out-def FILE         also write the result as DEF (for diffing against a golden)
  --dry-run              report the ring, write nothing
  -o FILE                write the report to FILE instead of stdout
  --json                 emit JSON (the default)
  --describe             print a machine-readable JSON description of the command

EXIT STATUS:
  0  ok       the ring was created
  1  refused  the die cannot carry a ring with these sites and offsets
  2  error    usage error, unreadable database, unknown site, or a failed write
";


/// The pin, inherited from the crate every engine already depends on.
const CRATE_PIN: &str = vyges_opendb::OPENROAD_PIN;

/// The pin this binary was built against, injected into the descriptor at print time.
///
/// 🔑 **One definition for the whole programme, inherited rather than typed.** The SHA lives in
/// `openroad-pin.yaml` in `vyges-opendb-lib` and reaches here through `vyges-opendb`, which this
/// engine already depends on. Before this, every engine spelled the pin out in its own
/// `--describe` prose, and four of them were still quoting the previous one a day after it moved.
///
/// ⚠️ **It reports what this BINARY was built against — not that the binary is current.** A stale
/// build reports its stale pin quite happily. That is the point: a harness compares this against
/// the oracle image it is about to launch and refuses on a mismatch, which is the check that was
/// missing when two engines ran a whole gate against the previous pin's oracle.
const PIN_TOKEN: &str = "@OPENROAD_PIN@";

fn describe() -> String {
    DESCRIBE.replace(PIN_TOKEN, CRATE_PIN)
}

const DESCRIBE: &str = r#"{
  "schema": "vyges-tool-descriptor/1.1",
  "openroad_pin": "@OPENROAD_PIN@",
  "name": "pad",
  "summary": "IO pad and bump placement: the ring of IO rows around the die, and the cells placed into it",
  "maturity": "structured",
  "provenance_limitations": [
      "input_hash covers the argument vector, not the content of the .odb it names.",
      "SCOPE: every command listed in --help is implemented and dispatched -- the fake IO site (`make-fake-io-site`), the ring (`make-io-sites`), corner and pad placement (`place-corners`, `place-pad`, `place-pads`), IO fill, bond pads, terminals, the bump array and its removal, bump assignment, connection by abutment, and RDL routing. WHAT DIFFERS ACROSS THEM IS EVIDENCE, NOT EXISTENCE: the ring and corner/pad placement are measured against the reference cases (see MEASURED below); the rest are tested but not yet scored against a reference. An earlier version of this line claimed five of these were `not implemented` long after they shipped -- read a scope claim as a statement about EVIDENCE and check it against --help, which is generated from the same dispatch.",
      "A cell is refused a position by a LAYER-AWARE check, not a bounding-box one: a fixed instance blocks by box refined by its OVERLAP-layer outline where either side declares one, and anything sharing a layer blocks when the moving cell's shapes, grown by that layer's spacing, reach it. A COVER master (a bump) never blocks by box -- only by shared metal.",
      "SIMPLIFICATION: shape nets are not carried, so two shapes on the same net are treated as a conflict. The reference lets them touch. A cell being created has no nets, which is why every supported case is unaffected; a command placing already-connected cells would need them.",
      "ABSENCE, stated because the SCOPE line above lists what EXISTS and is therefore silent about what does not. ONE of the reference's fifteen commands has no counterpart here: `remove_io_rows`, which the reference ships and nothing tests. `make_fake_io_site` WAS also absent and is now implemented as `make-fake-io-site`, which is what unblocks the two largest pad designs the reference ships -- `skywater130_caravel` and `skywater130_coyote_tc` both open with it. Three OPTIONS of commands that do exist are not honoured: `rdl-route --bump-via` and `--pad-via` name an access via this engine does not build and are now REFUSED with exit 3 rather than accepted and ignored; `assign-io-bump --dont-route` writes nothing, which is faithful -- the reference stores it only in `ICeWall::routing_map_`, a member of the command object -- but it therefore cannot reach `rdl-route`, which is a separate process here, so a bump the reference would leave alone is routed. The reference has the same hole across its own `write_db`.",
      "RDL ROUTING is implemented here (`rdl-route`), not deferred elsewhere: bumps are connected to pads across the face of the die on one thick layer, over a graph built from that layer track grid and thinned so neighbouring wires cannot come closer than the requested spacing. This limitation previously said the router was deliberately out of scope, which stopped being true when it was built.",
      "The ring is the die area inset by the offset, corners sized from the corner site, and four edges truncated to WHOLE sites -- a remainder that does not fill a site is given up rather than rounded out.",
      "A corner's WIDTH is the larger of the corner site's width and the horizontal row's depth, so the row abutting it can be what sets the corner size.",
      "The left and right rows are laid on their side when the horizontal and vertical sites are THE SAME SITE, and upright when they differ. The reference compares the site objects; this command compares the names it was given, which is the same thing for a name that resolves to one site.",
      "MEASURED: the ring reproduces the reference row output exactly -- name, site, origin, orientation, direction, site count and pitch -- on all 26 cases that build one, including three real sky130 designs. Pad and corner placement match on all 6 comparable cases.",
      "Written against the reference pad sources at pin @OPENROAD_PIN@. The algorithm is reimplemented from the published behavior, not transliterated."
  ],
  "invocation": {
    "args_template": ["make-io-sites", "{odb}", "--horizontal-site", "{horizontal_site}", "--vertical-site", "{vertical_site}", "--corner-site", "{corner_site}", "--offset", "{offset}"],
    "optional": [
      { "arg": "out", "flag": "-o" },
      { "arg": "out_odb", "flag": "--out-odb" }
    ],
    "emits_json": true
  },
  "inputs": {
    "type": "object",
    "required": ["odb", "horizontal_site", "vertical_site", "corner_site", "offset"],
    "properties": {
      "odb": { "type": "string", "description": "path to the design database (.odb)" },
      "horizontal_site": { "type": "string", "description": "site for the left and right rows" },
      "vertical_site": { "type": "string", "description": "site for the bottom and top rows" },
      "corner_site": { "type": "string", "description": "site for the four corners" },
      "offset": { "type": "string", "description": "inset from the die on every edge, in microns" },
      "out_odb": { "type": "string", "description": "write the database here instead of in place" },
      "out": { "type": "string", "description": "write the report to FILE instead of stdout" }
    }
  },
  "consumes": ["odb"],
  "produces": ["odb"],
  "artifacts": [ { "role": "ring_report", "field": "report_path" } ],
  "assertion": {
    "id": "ring-created",
    "field": "status",
    "pass_when": { "eq": "ok" }
  }
}
"#;

#[derive(Debug, Default)]
struct Opts {
    odb: String,
    keys: Vec<(String, String)>,
    dry_run: bool,
    mirror: bool,
}

impl Opts {
    fn get(&self, k: &str) -> Option<&str> {
        self.keys.iter().find(|(a, _)| a == k).map(|(_, v)| v.as_str())
    }
    fn need(&self, k: &str) -> Result<&str, String> {
        self.get(k).ok_or_else(|| format!("--{k} is required"))
    }
}

fn parse_opts(args: &[String]) -> Result<Opts, String> {
    let mut o = Opts::default();
    let mut odb = None;
    let mut i = 0;
    while i < args.len() {
        let a = args[i].as_str();
        match a {
            "--json" => {}
            "--dry-run" => o.dry_run = true,
            "--mirror" => o.mirror = true,
            // ⚠️ Flags must be listed here. Anything else beginning with `--` is read as taking a
            // value, so an unlisted flag silently swallows the argument after it.
            "--allow-non-top-layer" => o.keys.push(("allow-non-top-layer".into(), "1".into())),
            "--dont-route" => o.keys.push(("dont-route".into(), "1".into())),
            "--allow45" => o.keys.push(("allow45".into(), "1".into())),
            "--fixed" => o.keys.push(("fixed".into(), "1".into())),
            "--grid-only" => o.keys.push(("grid-only".into(), "1".into())),
            "--wires" => o.keys.push(("wires".into(), "1".into())),
            "--rebuild-each" => o.keys.push(("rebuild-each".into(), "1".into())),
            a if a.starts_with("--") || a == "-o" => {
                i += 1;
                let v = args.get(i).cloned().ok_or_else(|| format!("{a} needs a value"))?;
                o.keys.push((a.trim_start_matches('-').to_string(), v));
            }
            a if a.starts_with('-') => return Err(format!("unknown option `{a}`")),
            // ⚠️ A second bare word is rejected, not taken. Silently overwriting the design path
            // would make `pad make-io-bump-array design.odb 200 --origin ...` read a file named
            // `200` -- an unquoted list is a common way to arrive here, and the failure would look
            // like a missing file rather than a mistyped command.
            a if odb.is_some() => return Err(format!("unexpected argument `{a}`")),
            a => odb = Some(a.to_string()),
        }
        i += 1;
    }
    o.odb = odb.ok_or("a path to a .odb is required")?;
    Ok(o)
}

/// A rotation argument, in odb's spelling.
fn rotation(opts: &Opts, key: &str) -> Result<Orient, String> {
    match opts.get(key) {
        None => Ok(Orient::R0),
        Some(v) => Orient::parse(v)
            .ok_or_else(|| format!("--{key}: `{v}` is not an orientation (R0, R90, MX, MXR90, …)")),
    }
}

/// Read a site's dimensions, failing loudly if the design has no such site.
///
/// A missing site is a usage error, not an empty ring: silently building nothing would look like a
/// design that cannot carry a ring.
fn site(db: &Db, name: &str) -> Result<Site, String> {
    let (w, h) = (db.site_get_width(name), db.site_get_height(name));
    if w <= 0 || h <= 0 {
        return Err(format!("no site named `{name}` in this design"));
    }
    Ok(Site { name: name.to_string(), width: w, height: h })
}

fn def_dir(dir: RowDir) -> &'static str {
    match dir {
        RowDir::Horizontal => "HORIZONTAL",
        RowDir::Vertical => "VERTICAL",
    }
}

/// Read a row back from the database.
///
/// ℹ️ By NAME, which is safe here and is not always: `tap`'s cut rows can share a name, and a
/// by-name accessor then silently returns the first. The ring's row names are unique by
/// construction — one per edge, per corner, per ring index.
fn read_row(db: &Db, name: &str) -> Option<RowGeom> {
    let spacing = db.row_get_spacing(name);
    let sites = db.row_get_site_count(name);
    if spacing <= 0 || sites <= 0 {
        return None;
    }
    Some(RowGeom {
        name: name.to_string(),
        bbox: (
            db.row_get_b_box_x_min(name),
            db.row_get_b_box_y_min(name),
            db.row_get_b_box_x_max(name),
            db.row_get_b_box_y_max(name),
        ),
        orient: Orient::parse(&db.row_get_orient(name)).unwrap_or(Orient::R0),
        origin: (db.row_get_origin_x(name), db.row_get_origin_y(name)),
        spacing,
        site_count: sites,
    })
}

/// A master's shapes, moved to where a cell placed at `at` with this orientation would put them.
///
/// Obstructions and pin shapes together — the per-layer clearance check does not distinguish them,
/// and a cell's metal is its metal whichever collection it came from.
///
/// ℹ️ Nets are not carried. The reference lets two shapes on the SAME net touch; a corner being
/// created has no nets at all, so every shared-layer overlap is a conflict for it either way. A
/// command that places cells already connected to nets would need them.
fn cell_shapes(db: &Db, inst: &str, master: &str, orient: Orient, at: (i32, i32)) -> Vec<Shape> {
    let (mw, mh) = match master_size(db, master) {
        Ok(s) => s,
        Err(_) => return Vec::new(),
    };
    let mut out = Vec::new();
    let mut push = |layer: i64, r: Rect, net: Option<String>| {
        out.push(Shape {
            layer: db.layer_name_by_number(layer),
            rect: transform(r, (mw, mh), orient, at),
            net,
        })
    };

    // A master's own obstructions belong to no terminal, so they belong to no net.
    for (layer, x0, y0, x1, y1) in db.master_obstruction_boxes(master).unwrap_or_default() {
        push(layer, (x0, y0, x1, y1), None);
    }

    // ⚠️ **Per terminal, so each shape keeps the net it is on.** Taking every pin box in one go
    // loses which terminal a shape came from, and with it the net — and a shape with no net can
    // never match another, so the cell is refused wherever its metal meets anything. That is
    // exactly wrong for a bump sitting over the pad it serves: they are on the same net, they are
    // *meant* to touch, and the reference lets them.
    let terms = db.iterm_names(inst);
    if terms.is_empty() {
        // The instance does not exist yet — a cell about to be created has no connections.
        for (layer, x0, y0, x1, y1) in db.master_pin_boxes(master).unwrap_or_default() {
            push(layer, (x0, y0, x1, y1), None);
        }
        return out;
    }
    for term in terms {
        let net = db.net_of(inst, &term);
        let net = (!net.is_empty()).then_some(net);
        for (layer, x0, y0, x1, y1) in db.mterm_pin_boxes(master, &term).unwrap_or_default() {
            push(layer, (x0, y0, x1, y1), net.clone());
        }
    }
    out
}

/// The OVERLAP-layer part of a cell's shapes — its true outline, where it declares one.
fn cell_outline(db: &Db, shapes: &[Shape]) -> Vec<Rect> {
    outline_of(shapes, &|layer| {
        db.layer_get_type(layer).unwrap_or_default() == "OVERLAP"
    })
}

/// Everything a cell must not land on.
///
/// Two filters, and both matter — without them a correct placement is refused:
///
/// - ⚠️ **Only FIXED instances block.** A merely `PLACED` cell is not yet committed and the
///   reference walks straight past it. Testing "is it placed" instead rejects positions that are
///   perfectly legal.
/// - ⚠️ **A COVER master does not block.** Bumps sit *over* the die, not in the ring, so a bump
///   above a corner is not in its way. The reference routes them into a separate set used for RDL
///   routing instead.
///
/// ℹ️ Routing **obstructions** are deliberately absent: the reference puts those in that same
/// RDL set, not in the placement check. Placement blockages are what would belong here, and no
/// case among the supported ones uses one.
///
/// `skip` is the cell being placed — an instance that already exists must not block itself, or
/// re-running a placement would refuse the position it already holds.
/// Placement blockages, which forbid a cell outright wherever they reach.
///
/// ⚠️ Not the same as a routing obstruction (which [`blockers`] carries): a blockage has no layer,
/// so there is nothing to compare per layer and nothing an outline can refine.
fn blockages(db: &Db) -> Vec<(i32, i32, i32, i32)> {
    db.blockage_boxes().unwrap_or_default()
}

fn blockers(db: &Db, skip: &str) -> Vec<Blocker> {
    let mut out: Vec<Blocker> = Vec::new();
    for name in db.inst_names() {
        if name == skip {
            continue;
        }
        if !matches!(db.inst_get_placement_status(&name).as_str(), "FIRM" | "LOCKED" | "COVER") {
            continue;
        }
        let Ok(b) = db.inst_bbox(&name) else { continue };
        let [x0, y0, x1, y1] = b[..] else { continue };

        let master = db.inst_get_master(&name);
        // ⚠️ **Prefix, not equality.** odb reports a master's class as the LEF spells it, and
        // `CLASS COVER BUMP` comes back as `"COVER BUMP"`. An equality test against `"COVER"`
        // matches nothing, blocks every bump, and fails silently — the same trap `tap` hit with
        // LEF58 endcap types.
        let is_cover =
            db.master_get_type(&master).unwrap_or_default().starts_with("COVER");
        let orient = Orient::parse(&db.inst_get_orient(&name)).unwrap_or(Orient::R0);
        let shapes = cell_shapes(db, &name, &master, orient, (x0, y0));
        out.push(Blocker {
            name,
            bbox: (x0, y0, x1, y1),
            outline: cell_outline(db, &shapes),
            // A cover cell sits OVER the die and is judged only by the metal it shares with the
            // cell being placed — never by its bounding box.
            by_box: !is_cover,
            // ⚠️ **Either box or metal, never both.** The reference files a fixed instance into one
            // of two collections: an ordinary cell by box and outline, a cover cell by its shapes
            // per layer. Carrying both here refuses two ordinary cells placed flush against each
            // other, because their metal is within a layer's spacing even though their boxes only
            // touch. That is legal, and common: pads abut.
            shapes: if is_cover { shapes } else { Vec::new() },
        });
    }
    // Routing obstructions take part in the per-layer check, not the box one.
    for (layer, x0, y0, x1, y1) in db.obstruction_boxes().unwrap_or_default() {
        out.push(Blocker {
            name: format!("obstruction@{layer}"),
            bbox: (x0, y0, x1, y1),
            outline: vec![],
            by_box: false,
            shapes: vec![Shape {
                layer: db.layer_name_by_number(layer),
                rect: (x0, y0, x1, y1),
                net: None,
            }],
        });
    }
    out
}

/// The size of a master, as the placer needs it.
fn master_size(db: &Db, master: &str) -> Result<(i32, i32), String> {
    let (w, h) = (db.master_get_width(master) as i32, db.master_get_height(master) as i32);
    if w <= 0 || h <= 0 {
        return Err(format!("no master named `{master}` in this design"));
    }
    Ok((w, h))
}

/// Write the instance out, creating it only if the design does not already have it.
fn commit(db: &mut Db, p: &Placement, create: bool) -> Result<(), String> {
    if create {
        db.create_inst(&p.master, &p.name).map_err(|e| format!("cannot create {}: {e}", p.name))?;
    }
    db.inst_set_orient(&p.name, &format!("{:?}", p.orient))
        .map_err(|e| format!("cannot orient {}: {e}", p.name))?;
    db.inst_set_location(&p.name, p.x, p.y)
        .map_err(|e| format!("cannot place {}: {e}", p.name))?;
    db.inst_set_placement_status(&p.name, "FIRM")
        .map_err(|e| format!("cannot fix {}: {e}", p.name))?;
    Ok(())
}

/// **C5, C6** — a cell in each of the four corner rows.
///
/// ⚠️ A corner that would land on something already there is **skipped**, not moved: the reference
/// drops it and warns. One reference case places only three corners for exactly this reason, so
/// placing all four unconditionally does not merely differ, it fails.
fn place_corners(args: &[String]) -> ExitCode {
    let (opts, mut db) = match open(args) {
        Ok(v) => v,
        Err(code) => return code,
    };
    let master = match opts.need("master").map(str::to_string) {
        Ok(m) => m,
        Err(e) => {
            diag!("vyges-pad: {e}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    let ring_index: i32 = match opts.get("ring-index") {
        None => -1,
        Some(v) => match v.parse() {
            Ok(n) => n,
            Err(_) => {
                diag!("vyges-pad: --ring-index wants a whole number");
                return ExitCode::from(2);
            }
        },
    };
    let size = match master_size(&db, &master) {
        Ok(s) => s,
        Err(e) => {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    };

    let mut placed = Vec::new();
    let mut skipped = Vec::new();
    for row_name in corner_row_names(ring_index) {
        let Some(row) = read_row(&db, &row_name) else {
            diag!("vyges-pad: no row `{row_name}` to place a corner in");
            return ExitCode::from(2);
        };
        let p = corner_placement(&row, &master);
        let (dx, dy) = oriented_size(size.0, size.1, p.orient);
        let bbox = (p.x, p.y, p.x + dx, p.y + dy);
        let shapes = cell_shapes(&db, &p.name, &master, p.orient, (p.x, p.y));
        let outline = cell_outline(&db, &shapes);
        if let Some(why) = refuse(
            &p.name,
            bbox,
            &outline,
            &shapes,
            &blockers(&db, &p.name),
            &blockages(&db),
            &|layer| db.layer_get_spacing(layer),
        ) {
            // `placeCorners`: a corner it would create is not generated (PAD-45); one already in
            // the design is left unplaced (PAD-46).
            if db.inst_master(&p.name).is_empty() {
                warning!(45, "Skipping corner cell generation for {} due to overlapping instances", p.name);
            } else {
                warning!(46, "Skipping corner cell placement for {} due to overlapping instances", p.name);
            }
            skipped.push(format!("{} ({why:?})", p.name));
            continue;
        }
        if !opts.dry_run {
            if let Err(e) = commit(&mut db, &p, true) {
                diag!("vyges-pad: {e}");
                return ExitCode::from(2);
            }
        }
        placed.push(p);
    }
    finish(&opts, &mut db, "corners", &placed, &skipped)
}

/// `make_fake_io_site` — a PAD-class site for a ring whose LEF defines no IO site of its own.
///
/// 🔑 **`ICeWall::makeFakeSite` is four lines and the call SEQUENCE is the whole command.** It runs
/// BEFORE `make_io_sites`, which then resolves `-horizontal_site`/`-vertical_site`/`-corner_site`
/// by name across every library — so the site this creates in `FAKE_IO` is found exactly as a
/// LEF-defined one is. `skywater130_caravel` and `skywater130_coyote_tc` each open with two of
/// these and place their entire ring on them.
///
/// ⚠️ **Microns in, database units down.** Upstream's Tcl wrapper converts with
/// `ord::microns_to_dbu` before the C++ sees anything, so the conversion belongs at this boundary.
/// Passing microns through would make a 100 µm site 100 DBU wide and the ring would collapse
/// silently — a wrong ring, not an error.
fn make_fake_io_site(args: &[String]) -> ExitCode {
    let (opts, mut db) = match open(args) {
        Ok(v) => v,
        Err(code) => return code,
    };
    let dbu = db.dbu_per_micron();

    let built = (|| -> Result<String, String> {
        let name = opts.need("name")?.to_string();
        let um = |k: &str| -> Result<i32, String> {
            let v: f64 = opts.need(k)?.parse().map_err(|_| format!("--{k} wants microns"))?;
            Ok((v * dbu as f64).round() as i32)
        };
        let (w, h) = (um("width")?, um("height")?);
        if w <= 0 || h <= 0 {
            return Err("--width and --height must be positive".into());
        }
        if !opts.dry_run {
            db.create_fake_site(&name, w, h).map_err(|e| format!("cannot create site {name}: {e}"))?;
        }
        Ok(format!("{name}: {w} x {h} dbu"))
    })();

    let made = match built {
        Ok(v) => vec![v],
        Err(e) => {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    };
    finish_report(&opts, &mut db, "fake-io-site", &made, &[], None)
}

/// **C1–C4** — one pad at a location along a row.
fn place_pad(args: &[String]) -> ExitCode {
    let (opts, mut db) = match open(args) {
        Ok(v) => v,
        Err(code) => return code,
    };
    let dbu = db.dbu_per_micron();

    let built = (|| -> Result<(Placement, (i32, i32), bool), String> {
        let inst = opts.need("inst")?.to_string();
        let row_name = opts.need("row")?.to_string();
        let location_um: f64 =
            opts.need("location")?.parse().map_err(|_| "--location wants microns".to_string())?;
        let location = (location_um * dbu as f64).round() as i32;

        let existing = db.inst_names().iter().any(|n| n == &inst);
        let master = match opts.get("master") {
            Some(m) => m.to_string(),
            None if existing => db.inst_get_master(&inst),
            None => return Err(format!("cannot create {inst} without --master")),
        };
        // The reference refuses a master that contradicts the instance already in the design,
        // rather than silently re-mastering it.
        if existing {
            let have = db.inst_get_master(&inst);
            if !have.is_empty() && have != master {
                return Err(format!("master mismatch for {inst}: it is {have}, not {master}"));
            }
        }

        let row = read_row(&db, &row_name).ok_or(format!("no row named `{row_name}`"))?;
        let edge = row.edge().ok_or(format!("`{row_name}` is not an IO row"))?;
        let size = master_size(&db, &master)?;

        let base = if opts.mirror {
            let site = db.row_get_site(&row_name);
            mirror_base(edge, db.site_get_width(&site), db.site_get_height(&site))
        } else {
            Orient::R0
        };
        let index = snap_to_site(location, &row, edge);
        let (x, y, orient) = place_in_row(index, &row, edge, size.0, size.1, base);
        Ok((Placement { name: inst, master, x, y, orient }, size, !existing))
    })();

    let (p, size, create) = match built {
        Ok(v) => v,
        Err(e) => {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    };
    let _ = size;
    if !opts.dry_run {
        if let Err(e) = commit(&mut db, &p, create) {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    }
    finish(&opts, &mut db, "pad", &[p], &[])
}

/// Parse, open the database, and check it has a scale. Shared by every verb.
fn open(args: &[String]) -> Result<(Opts, Db), ExitCode> {
    let opts = match parse_opts(args) {
        Ok(o) => o,
        Err(e) => {
            diag!("vyges-pad: {e}\n\n{USAGE}");
            return Err(ExitCode::from(2));
        }
    };
    let db = match Db::open(&opts.odb) {
        Ok(d) => d,
        Err(e) => {
            diag!("vyges-pad: cannot read {}: {e}", opts.odb);
            return Err(ExitCode::from(2));
        }
    };
    if db.dbu_per_micron() <= 0 {
        diag!("vyges-pad: no DBU scale");
        return Err(ExitCode::from(2));
    }
    Ok((opts, db))
}

/// Write the database and the report, and pick the exit status.
fn finish(
    opts: &Opts,
    db: &mut Db,
    what: &str,
    placed: &[Placement],
    skipped: &[String],
) -> ExitCode {
    if !opts.dry_run {
        let out_odb = opts.get("out-odb").unwrap_or(&opts.odb).to_string();
        if let Err(e) = db.write(&out_odb) {
            diag!("vyges-pad: cannot write {out_odb}: {e}");
            return ExitCode::from(2);
        }
        if let Some(path) = opts.get("out-def") {
            if let Err(e) = db.write_def(path) {
                diag!("vyges-pad: cannot write {path}: {e}");
                return ExitCode::from(2);
            }
        }
    }
    emit_placement_events(what, placed, skipped);
    let report = placement_json(what, placed, skipped);
    match opts.get("o") {
        Some(path) => {
            if let Err(e) = std::fs::write(path, format!("{report}\n")) {
                diag!("vyges-pad: cannot write {path}: {e}");
                return ExitCode::from(2);
            }
        }
        None => println!("{report}"),
    }
    // A skipped corner is the reference's own behaviour, not a failure of this run.
    if placed.is_empty() {
        ExitCode::from(1)
    } else {
        ExitCode::SUCCESS
    }
}

/// Write out and report a command whose result is connections rather than placements.
/// ⛔ **`failure` is how a command says it did NOT do the job.** `route()` ends with
///
/// ```text
/// const int failed_net_count = reportFailedRoutes();
/// ... writeToDb still runs ...
/// if (failed_net_count > 0) logger_->error(utl::PAD, 7, "Failed to route {} nets.", ...);
/// ```
///
/// — the database is written **and then** the command errors. Reporting `"status": "ok"` and
/// exiting 0 after leaving nets unrouted is the `vacuous` failure this suite reserves a word for:
/// a pass that came from a run which did not do what was asked.
fn finish_report(
    opts: &Opts,
    db: &mut Db,
    what: &str,
    made: &[String],
    removed: &[String],
    failure: Option<String>,
) -> ExitCode {
    if !opts.dry_run {
        let out_odb = opts.get("out-odb").unwrap_or(&opts.odb).to_string();
        if let Err(e) = db.write(&out_odb) {
            diag!("vyges-pad: cannot write {out_odb}: {e}");
            return ExitCode::from(2);
        }
        if let Some(path) = opts.get("out-def") {
            if let Err(e) = db.write_def(path) {
                diag!("vyges-pad: cannot write {path}: {e}");
                return ExitCode::from(2);
            }
        }
    }
    let quoted = |v: &[String]| {
        v.iter().map(|s| format!("\"{}\"", escape(s))).collect::<Vec<_>>().join(", ")
    };
    let status = if failure.is_some() { "failed" } else { "ok" };
    let report = format!(
        "{{\n  \"tool\": \"vyges-pad\",\n  \"command\": \"{what}\",\n  \"status\": \"{status}\",\n  \
         \"connections\": {},\n  \"removed\": [{}],\n  \"made\": [{}]\n}}",
        made.len(),
        quoted(removed),
        quoted(made),
    );
    match opts.get("o") {
        Some(path) => {
            if let Err(e) = std::fs::write(path, format!("{report}\n")) {
                diag!("vyges-pad: cannot write {path}: {e}");
                return ExitCode::from(2);
            }
        }
        None => println!("{report}"),
    }
    // ⚠️ Zero connections is a legitimate answer here -- a ring with nothing touching is unusual,
    // not wrong -- so this does not take the empty-result exit code the placement path uses.
    match failure {
        Some(why) => {
            diag!("vyges-pad: {why}");
            ExitCode::from(1)
        }
        None => ExitCode::SUCCESS,
    }
}

/// ⚠️ Instance names arrive with DEF's own escaping — `u_io\\[10\\]` is one name, backslashes and
/// all. Writing them into JSON unquoted produces a file no JSON parser will read, which is a bug
/// in the report rather than in the design.
fn escape(s: &str) -> String {
    s.replace('\\', "\\\\").replace('"', "\\\"")
}

fn placement_json(what: &str, placed: &[Placement], skipped: &[String]) -> String {
    let list = placed
        .iter()
        .map(|p| {
            format!(
                "    {{\"inst\": \"{}\", \"master\": \"{}\", \"x\": {}, \"y\": {}, \
                 \"orient\": \"{:?}\"}}",
                p.name, p.master, p.x, p.y, p.orient
            )
        })
        .collect::<Vec<_>>()
        .join(",\n");
    let missed =
        skipped.iter().map(|s| format!("\"{}\"", escape(s))).collect::<Vec<_>>().join(", ");
    format!(
        "{{\n  \"tool\": \"vyges-pad\",\n  \"command\": \"{what}\",\n  \"status\": \"{}\",\n  \
         \"placed\": {},\n  \"skipped\": [{missed}],\n  \"placements\": [\n{list}\n  ]\n}}",
        if placed.is_empty() { "refused" } else { "ok" },
        placed.len(),
    )
}

fn emit_placement_events(what: &str, placed: &[Placement], skipped: &[String]) {
    use vyges_events::{Event, Severity};
    for s in skipped {
        // Upstream warns and moves on. Saying so is the difference between "there is no corner
        // there" and "nobody looked".
        vyges_events::emit(
            &Event::new(
                "vyges-pad",
                Severity::Warn,
                format!("skipping {s}"),
            )
            .with_code("PAD-SKIP-OVERLAP")
            .with_objects(vec![format!("inst:{s}")]),
        );
    }
    vyges_events::emit(
        &Event::new(
            "vyges-pad",
            Severity::Info,
            format!("{what}: placed {}, skipped {}", placed.len(), skipped.len()),
        )
        .with_code("PAD-PLACED"),
    );
}

/// A placed cell's size on the die, after its orientation.
fn oriented_size_of(db: &Db, master: &str, orient: Orient) -> (i32, i32) {
    let (w, h) = master_size(db, master).unwrap_or((0, 0));
    oriented_size(w, h, orient)
}

/// Every pad instance, gathered row by row exactly as the reference gathers them.
///
/// Fixed, not a cover cell, and overlapping a row. ⚠️ **All** rows, core rows included — that is
/// what the reference iterates, and narrowing it to the IO rows would be a different census.
fn pad_insts(db: &Db) -> Vec<PadInst> {
    let names = db.inst_names();
    let mut out = Vec::new();
    // ⚠️ **Row by row, not instance by instance.** The two visit the same set and produce a
    // different ORDER, and order decides which terminal names a net created by abutment. Doing a
    // single pass over instances gets identical connectivity and the wrong net names.
    for row in db.row_names().unwrap_or_default() {
        let r = (
            db.row_get_b_box_x_min(&row),
            db.row_get_b_box_y_min(&row),
            db.row_get_b_box_x_max(&row),
            db.row_get_b_box_y_max(&row),
        );
        for name in &names {
            if !matches!(db.inst_get_placement_status(name).as_str(), "FIRM" | "LOCKED" | "COVER")
            {
                continue;
            }
            if db.master_is_cover(&db.inst_get_master(name)) {
                continue;
            }
            let Some(inst) = read_inst(db, name) else { continue };
            // ⚠️ `intersects` here is the strict test: a cell merely grazing a row's edge is not
            // in that row. This is the clearance predicate, not the abutment one.
            if !intersects(inst.bbox, r) {
                continue;
            }
            // ⚠️ A cell reaching into two rows is collected TWICE, deliberately: the reference
            // does the same, and deduplicating would change the order everything below depends on.
            out.push(inst);
        }
    }
    out
}

/// One instance with its terminals' shapes moved onto the die.
///
/// The single place that reads an instance's geometry. Both the abutment census and the bond-pad
/// pairing use it: a second copy would be free to drift from this one, silently.
fn read_inst(db: &Db, name: &str) -> Option<PadInst> {
    let master = db.inst_get_master(name);
    let b = db.inst_bbox(name).ok()?;
    let [x0, y0, x1, y1] = b[..] else { return None };
    let (mw, mh) = master_size(db, &master).ok()?;
    let orient = Orient::parse(&db.inst_get_orient(name)).unwrap_or(Orient::R0);
    let terms = db
        .master_get_m_terms(&master)
        .into_iter()
        .map(|term| {
            let shapes = db
                .mterm_pin_boxes(&master, &term)
                .unwrap_or_default()
                .into_iter()
                .map(|(layer, a, b, c, d)| {
                    (layer, transform((a, b, c, d), (mw, mh), orient, (x0, y0)))
                })
                .collect();
            let net = db.iterm_get_net(name, &term);
            Terminal {
                supply: matches!(db.iterm_get_sig_type(name, &term).as_str(), "POWER" | "GROUND"),
                name: term,
                shapes,
                net: (!net.is_empty()).then_some(net),
            }
        })
        .collect();
    Some(PadInst { name: name.to_string(), bbox: (x0, y0, x1, y1), terms })
}

/// **A6** — mark a net special, and settle its signal type.
fn make_special(db: &mut Db, net: &str) -> Result<(), String> {
    let iterms: Vec<(String, String)> = db
        .net_get_i_terms(net)
        .iter()
        .filter_map(|t| t.rsplit_once('/').map(|(i, p)| (i.to_string(), p.to_string())))
        .collect();
    let types: Vec<(bool, String)> = iterms
        .iter()
        .map(|(i, p)| {
            let ty = db.iterm_get_sig_type(i, p);
            (matches!(ty.as_str(), "POWER" | "GROUND"), ty)
        })
        .collect();
    let sig = special_sig_type(&db.net_get_sig_type(net), &types);

    db.net_set_special(net).map_err(|e| format!("cannot mark {net} special: {e}"))?;
    for (i, p) in &iterms {
        db.iterm_set_special(i, p).map_err(|e| format!("cannot mark {i}/{p} special: {e}"))?;
    }
    for bterm in db.net_get_b_terms(net) {
        db.bterm_set_special(&bterm).map_err(|e| format!("cannot mark {bterm} special: {e}"))?;
        db.bterm_set_sig_type(&bterm, &sig).map_err(|e| format!("cannot type {bterm}: {e}"))?;
    }
    db.net_set_sig_type(net, &sig).map_err(|e| format!("cannot type {net}: {e}"))
}

/// **G9** — the pin shapes the router has to reach, per net.
///
/// One target per pin rectangle on the routing layer, on every **placed** instance the net
/// touches. ⚠️ Unplaced instances are skipped rather than routed to where they are not.
///
/// 🔑 **A POLYGON port is not a rectangle and is not treated as one.** The reference reads the two
/// forms through separate calls — `getPolygonGeometry()` then `getGeometry(false)` — and gives them
/// different rules:
///
/// - a **rectangle** contributes one target: the whole box;
/// - a **polygon** is first shrunk by half the wire width, and then contributes one small target
///   square, of side `width/2`, at the midpoint of each of its **axis-aligned edges only**. Only
///   if the shrunken polygon has no axis-aligned edge at all does every edge contribute one.
///
/// ⛔ Reading a polygon as its enclosing rectangle, or letting `getGeometry()` decompose it into
/// rectangles (which is that call's default), both give a wrong answer with no error: an octagonal
/// bump pad has four targets on its flat sides, not one in its middle and not a staircase.
/// **G6** — every place on a net a wire may land.
///
/// ⛔ **`access` is the `-bump_via` / `-pad_via` configuration**: `(other layer, via name)` for a
/// COVER terminal and for a non-cover one. `generateRoutingTargets` accepts pin geometry on the
/// routing layer **or** on the via's other layer, and for the latter the target is not the pin at
/// all — it is the via's own enclosure box on that layer, recentred on the pin, which is where the
/// via will be dropped.
fn rdl_targets(
    db: &Db,
    net: &str,
    layer: &str,
    width: i32,
    access: (&Option<(String, String)>, &Option<(String, String)>),
) -> Vec<rdl::Target> {
    let mut out = Vec::new();
    for iterm in db.net_get_i_terms(net) {
        let Some((inst, term)) = iterm.rsplit_once('/') else { continue };
        if !db.inst_is_placed(inst) {
            continue;
        }
        let master = db.inst_get_master(inst);
        // ⛔ A terminal marked `RDL_ROUTE 0` is skipped — on the ITERM **or** on the MTERM behind
        // it, either one is enough. ⚠️ Absent is not false: a terminal with no property at all is
        // routed normally, so the three states have to stay distinct all the way down.
        let blocked = |v: Option<bool>| v == Some(false);
        if blocked(db.iterm_bool_property(&iterm, "RDL_ROUTE").unwrap_or(None))
            || blocked(db.mterm_bool_property(&master, term, "RDL_ROUTE").unwrap_or(None))
        {
            continue;
        }
        let first = out.len();
        let orient = Orient::parse(&db.inst_get_orient(inst)).unwrap_or(Orient::R0);
        let origin = (db.inst_get_origin_x(inst), db.inst_get_origin_y(inst));

        // ⚠️ Which via applies is decided by the TERMINAL's kind, not the net's.
        let cover = db.master_is_cover(&master);
        let via_cfg = if cover { access.0 } else { access.1 };
        let other_layer = via_cfg.as_ref().map(|(l, _)| l.as_str()).unwrap_or("");

        // The via's enclosure on the other layer, recentred on a pin box's centre. This is the
        // whole of the `use_via` branch: the pin's own shape is discarded and the via's is used.
        let via_target = |c: (i32, i32)| -> Option<(i32, i32, i32, i32)> {
            let (ol, via) = via_cfg.as_ref()?;
            for (l, x0, y0, x1, y1) in db.tech_via_boxes(via).unwrap_or_default() {
                if db.layer_name_by_number(l) == *ol {
                    return Some((x0 + c.0, y0 + c.1, x1 + c.0, y1 + c.1));
                }
            }
            None
        };

        // ⚠️ Polygons first, matching the reference's call order. The points come back already
        // through the instance transform, and the shrink happens after it, not before.
        for (l, pts) in db.iterm_pin_polygons(&iterm).unwrap_or_default() {
            let found = db.layer_name_by_number(l);
            if found != layer && found != other_layer {
                continue;
            }
            // ⛔ **On the OTHER layer the pin's shape is not the target — the via's is.** The
            // reference replaces `box` with the via's enclosure recentred on the pin, sets
            // `use_via`, and pushes that single rect whole; the shrink-and-walk-the-edges path
            // below is skipped entirely.
            if found == other_layer {
                let bb = pts.iter().fold((i32::MAX, i32::MAX, i32::MIN, i32::MIN), |a, &(x, y)| {
                    (a.0.min(x), a.1.min(y), a.2.max(x), a.3.max(y))
                });
                if let Some(shape) = via_target((((bb.0 + bb.2) / 2), ((bb.1 + bb.3) / 2))) {
                    out.push(rdl::Target {
                        terminal: iterm.clone(),
                        centre: ((shape.0 + shape.2) / 2, (shape.1 + shape.3) / 2),
                        shape,
                        access: Vec::new(),
                        layer: found.clone(),
                    });
                }
                continue;
            }
            let small = db.polygon_bloat(&pts, -width / 2).unwrap_or_default();
            // ⚠️ `(a + b) / 2` and `width / 4` are integer divisions that truncate toward zero,
            // as they do in the reference. Rounding either changes the target centres.
            let make_rect = |p0: (i32, i32), p1: (i32, i32)| -> (i32, i32, i32, i32) {
                let c = ((p0.0 + p1.0) / 2, (p0.1 + p1.1) / 2);
                (c.0 - width / 4, c.1 - width / 4, c.0 + width / 4, c.1 + width / 4)
            };
            let mut push = |shape: (i32, i32, i32, i32)| {
                out.push(rdl::Target {
                    terminal: iterm.clone(),
                    centre: ((shape.0 + shape.2) / 2, (shape.1 + shape.3) / 2),
                    shape,
                    access: Vec::new(),
                    layer: layer.to_string(),
                });
            };
            let mut added = false;
            for w in small.windows(2) {
                if w[0].0 == w[1].0 || w[0].1 == w[1].1 {
                    push(make_rect(w[0], w[1]));
                    added = true;
                }
            }
            if !added {
                for w in small.windows(2) {
                    push(make_rect(w[0], w[1]));
                }
            }
        }

        // ⛔ …and then the rectangles, **excluding** the ones a polygon decomposes into. Taking
        // the default here would report every polygon twice, once in each form.
        for (l, x0, y0, x1, y1) in
            db.mterm_pin_boxes_excluding_polygons(&master, term).unwrap_or_default()
        {
            let found = db.layer_name_by_number(l);
            if found != layer && found != other_layer {
                continue;
            }
            let placed = pin_shape((x0, y0, x1, y1), orient, origin);
            // ⚠️ The via enclosure is centred on the pin AFTER the instance transform, because
            // the reference applies `xform` to the recentred box and the enclosure is symmetric.
            let shape = if found == other_layer {
                let c = ((placed.0 + placed.2) / 2, (placed.1 + placed.3) / 2);
                match via_target(c) {
                    Some(v) => v,
                    None => continue,
                }
            } else {
                placed
            };
            out.push(rdl::Target {
                terminal: iterm.clone(),
                centre: ((shape.0 + shape.2) / 2, (shape.1 + shape.3) / 2),
                shape,
                access: Vec::new(),
                layer: found.clone(),
            });
        }

        // 🔑 Per terminal, targets are sorted by centre then by shape — `compareRouteTargets`. With
        // one target per terminal the order was moot; with four on a bump pad it decides which
        // access point the router reaches for first.
        out[first..].sort_by_key(|t| (t.centre.0, t.centre.1, t.shape.0, t.shape.1, t.shape.2, t.shape.3));
    }
    out
}

/// **G8** — everything the RDL router must not run into, as bloated rectangles.
///
/// Four sources in the reference; the two that placed instances contribute are the ones every
/// design has:
///
/// 1. each master's **obstructions on the routing layer, minus its own pin shapes** — the pins are
///    what the router is trying to reach, so they are carved back out;
/// 2. each instance's pin shapes, which block everything except the net they belong to.
///
/// ⚠️ Bloating happens **before** the subtraction, not after. Bloating the result instead would
/// eat into the pin openings by the clearance and could close them entirely.
/// Returns the obstacles and, for each, the ITERM whose own pin metal produced it.
///
/// ⛔ **The source object is part of the rule, not bookkeeping.** `populateTerminalAccessPoints`
/// discards an access line that meets an obstruction *unless* that obstruction came from the very
/// terminal being reached: `satisfies([&target](const ObsValue& v) { return std::get<3>(v) !=
/// target.terminal; })`. Deciding it geometrically instead — excusing whatever happens to contain
/// the target's centre — excuses a NEIGHBOUR's metal that covers the pad, and the router then
/// reaches a terminal the reference cannot. Measured on `_overlapping_iterms`: `BUMP_1_16`'s pad
/// covers `u_v18_25`, upstream reaches it with **0** wires and we reached it with one.
fn rdl_obstructions(db: &Db, layer: &str, bloat: i32) -> rdl::Blockers {
    use vyges_loom::poly90::{Poly90Set, Rect as P90Rect};
    let grow = |r: (i32, i32, i32, i32)| (r.0 - bloat, r.1 - bloat, r.2 + bloat, r.3 + bloat);
    let on_layer = |v: Vec<(i64, i32, i32, i32, i32)>| -> Vec<(i32, i32, i32, i32)> {
        v.into_iter()
            .filter(|(l, ..)| db.layer_name_by_number(*l) == layer)
            .map(|(_, a, b, c, d)| (a, b, c, d))
            .collect()
    };

    let mut cache: std::collections::HashMap<String, Vec<(i32, i32, i32, i32)>> =
        std::collections::HashMap::new();
    let mut out = rdl::Blockers::default();

    for inst in db.inst_names() {
        if !db.inst_is_placed(&inst) {
            continue;
        }
        let master = db.inst_get_master(&inst);
        let orient = Orient::parse(&db.inst_get_orient(&inst)).unwrap_or(Orient::R0);
        let origin = (db.inst_get_origin_x(&inst), db.inst_get_origin_y(&inst));

        let shape = cache.entry(master.clone()).or_insert_with(|| {
            let add: Vec<P90Rect> = on_layer(db.master_obstruction_boxes(&master).unwrap_or_default())
                .into_iter()
                .map(|r| { let g = grow(r); P90Rect::new(g.0, g.1, g.2, g.3) })
                .collect();
            if add.is_empty() {
                return Vec::new();
            }
            let sub: Vec<P90Rect> = on_layer(db.master_pin_boxes(&master).unwrap_or_default())
                .into_iter()
                .map(|r| { let g = grow(r); P90Rect::new(g.0, g.1, g.2, g.3) })
                .collect();
            let mut set = Poly90Set::from_rects(&add);
            if !sub.is_empty() {
                set = set.difference(&Poly90Set::from_rects(&sub));
            }
            set.rects().into_iter().map(|r| (r.x0, r.y0, r.x1, r.y1)).collect()
        });
        for r in shape.clone() {
            // Already bloated, so it moves onto the die unchanged.
            // ⚠️ A master obstruction has no source terminal — upstream stores `nullptr` — so it
            // is never excused for anyone.
            out.push(rdl::Obstacle::Rect(pin_shape(r, orient, origin)), None);
        }

        // ⛔ **The instance's own pin metal, at its REAL shape.** `getITermShapes` reads the two
        // forms separately — `getPolygonGeometry()` for POLYGON ports, `getGeometry(false)` for
        // RECT ones — and bloats each **as a polygon**, so an octagonal bump pad stays an octagon.
        //
        // ⚠️ Taking `getGeometry()`'s default here instead reports the polygon a second time, as
        // the rectangles OpenDB decomposes it into — and that decomposition goes through
        // `polygon_90`, which cannot hold a 45° edge. The result is neither the same shape nor a
        // conservative cover of it: it over-covers one corner and under-covers the opposite one.
        for term in db.master_get_m_terms(&master) {
            for r in on_layer(db.mterm_pin_boxes_excluding_polygons(&master, &term).unwrap_or_default()) {
                out.push(
                    rdl::Obstacle::Rect(grow(pin_shape(r, orient, origin))),
                    Some(format!("{inst}/{term}")),
                );
            }
        }
        for term in db.master_get_m_terms(&master) {
            let iterm = format!("{inst}/{term}");
            for (l, pts) in db.iterm_pin_polygons(&iterm).unwrap_or_default() {
                if db.layer_name_by_number(l) != layer {
                    continue;
                }
                // Bloated as a polygon by the same library the reference calls; the points are
                // already through the instance transform.
                let ring = db.polygon_bloat(&pts, bloat).unwrap_or(pts);
                out.push(rdl::Obstacle::from_ring(ring), Some(iterm.clone()));
            }
        }
    }
    out
}

/// **G21** — obstructions that come from the DATABASE rather than from a placed instance:
/// existing special wires, and block-level routing obstructions.
///
/// 🔑 **`populateObstructions` walks every net in the block, not only the ones being routed.**
/// For each it inserts every special-wire box on the routing layer as an obstruction, bloated by
/// `width/2 + spacing`, and skips exactly one thing:
///
/// ```text
/// for swire in net->getSWires():
///     if is_routing_net && swire->getWireType() != FIXED:  continue
///     for box in swire->getWires():
///         if box->getTechLayer() != layer_:  continue
///         OCTILINEAR -> insert_obstruction_oct (the true octagon)
///         else       -> insert_obstruction_rect
/// ```
///
/// ⛔ **A FIXED swire on a net being routed still obstructs that net's own router.** The skip is
/// not "my own net's metal does not count" — it is narrower than that. `route()` destroys every
/// non-FIXED swire of the nets it is routing before it writes, so those are wires that are about
/// to cease to exist; a FIXED one is kept and must be routed around. `rdl_route_keep_existing`
/// is the case that says so: one pre-placed FIXED rectangle, and the reference lays 6 more wires
/// than a router that drives straight through it.
///
/// ⚠️ Block obstructions are bloated the same way and carry no net at all.
fn rdl_wire_obstructions(
    db: &Db,
    layer: &str,
    bloat: i32,
    routing: &std::collections::BTreeSet<String>,
    out: &mut rdl::Blockers,
) {
    let grow = |r: (i32, i32, i32, i32)| (r.0 - bloat, r.1 - bloat, r.2 + bloat, r.3 + bloat);
    for net in db.net_names() {
        let is_routing = routing.contains(&net);
        for (l, fixed, oct, x0, y0, x1, y1, w) in
            db.net_swire_obstacles(&net).unwrap_or_default()
        {
            if is_routing && !fixed {
                continue;
            }
            if db.layer_name_by_number(l) != layer {
                continue;
            }
            if oct {
                // ⚠️ `odb::Oct::bloat(margin)` keeps the endpoints and rebuilds at
                // `2 * (A + margin)`, where `A` is the stored `width / 2` — INTEGER division, so
                // on an odd width this is not `width + 2 * margin`.
                out.push(
                    rdl::Obstacle::from_ring(rdl::oct_points((x0, y0), (x1, y1), 2 * (w / 2 + bloat))),
                    None,
                );
            } else {
                out.push(rdl::Obstacle::Rect(grow((x0, y0, x1, y1))), None);
            }
        }
    }
    for (l, x0, y0, x1, y1) in db.obstruction_boxes().unwrap_or_default() {
        if db.layer_name_by_number(l) != layer {
            continue;
        }
        out.push(rdl::Obstacle::Rect(grow((x0, y0, x1, y1))), None);
    }
}

/// **G22** — the access vias' own enclosures, which `populateObstructions` adds LAST.
///
/// ```text
/// for (net, routing_pairs) in routing_targets_:
///   for (iterm, targets) in routing_pairs:
///     for target in targets:
///       if  isCoverTerm(target.terminal) && bump_accessvia_ -> insert_obstruction_rect(target.shape, ...)
///       elif !isCoverTerm(target.terminal) && pad_accessvia_ -> insert_obstruction_rect(target.shape, ...)
/// ```
///
/// ⚠️ It is the TARGET's shape, not the pin's, and it is added only when the via that kind of
/// terminal uses was actually given — a design with `-bump_via` and no `-pad_via` gets these for
/// its bumps alone.
fn rdl_via_obstructions(
    db: &Db,
    targets: &[rdl::Target],
    bloat: i32,
    have_bump_via: bool,
    have_pad_via: bool,
    out: &mut rdl::Blockers,
) {
    let grow = |r: (i32, i32, i32, i32)| (r.0 - bloat, r.1 - bloat, r.2 + bloat, r.3 + bloat);
    for t in targets {
        let Some((inst, _)) = t.terminal.rsplit_once('/') else { continue };
        let cover = db.master_is_cover(&db.inst_get_master(inst));
        if (cover && have_bump_via) || (!cover && have_pad_via) {
            out.push(rdl::Obstacle::Rect(grow(t.shape)), Some(t.terminal.clone()));
            // ⛔ **The ITERM is the source, and that is the whole point.** Upstream writes
            // `insert_obstruction_rect(target.shape, net, iterm, bloat)`, so the access-point
            // filter — which excuses `std::get<3>(value) == target.terminal` — lets a terminal
            // reach through its OWN via enclosure. Filing these unattributed makes every bump's
            // via block its own access: measured, `rdl_route_bump_via` produced **0 wires**.
        }
    }
}

/// **G1-G5** — the RDL routing grid.
///
/// ⚠️ Only the grid. The search, obstructions and rip-up are later stages, and asking for a route
/// exits 3 rather than producing one this engine cannot yet stand behind.
fn rdl_route(args: &[String]) -> ExitCode {
    let (opts, mut db) = match open(args) {
        Ok(v) => v,
        Err(code) => return code,
    };
    let dbu = db.dbu_per_micron();

    let built = (|| -> Result<rdl::Grid, String> {
        let layer = opts.need("layer")?;
        let um = |k: &str| -> Result<i32, String> {
            match opts.get(k) {
                None => Ok(0),
                Some(v) => v
                    .parse::<f64>()
                    .map(|n| (n * dbu as f64).round() as i32)
                    .map_err(|_| format!("--{k} wants a number, got `{v}`")),
            }
        };
        let (width, spacing) = (um("width")?, um("spacing")?);
        let (tx, ty) = db
            .track_grid(layer)
            .map_err(|e| format!("no track grid on `{layer}`: {e}"))?;
        Ok(rdl::grid(&tx, &ty, width, spacing))
    })();

    let g = match built {
        Ok(v) => v,
        Err(e) => return unsupported_or_error(&e),
    };
    let allow45 = opts.get("allow45").is_some();

    let layer = opts.get("layer").unwrap_or_default().to_string();

    // ⛔ **`-bump_via` / `-pad_via`: the terminal's metal need not be on the routing layer.**
    // `getOtherLayer(via)` is whichever of the via's two layers is NOT the routing layer, and
    // `generateRoutingTargets` then accepts pin geometry there — making the via's own enclosure,
    // recentred on the pin, the target. `writeToDb` drops the via at that end afterwards.
    //
    // ⚠️ PAD-107/108: the reference errors when the named tech via does not exist, rather than
    // routing without it.
    let other_layer_of = |v: &str| -> Option<String> {
        for which in ["bottom", "top"] {
            match db.tech_via_layer(v, which) {
                Ok(l) if !l.is_empty() && l != layer => return Some(l),
                _ => {}
            }
        }
        None
    };
    let mut via_err = None;
    let mut resolve = |key: &str| -> Option<(String, String)> {
        let v = opts.get(key)?.to_string();
        match other_layer_of(&v) {
            Some(l) => Some((l, v)),
            None => {
                via_err = Some(format!(
                    "--{key} names `{v}`, which is not a tech via with a layer other than `{layer}`"
                ));
                None
            }
        }
    };
    let bump_via = resolve("bump-via");
    let pad_via = resolve("pad-via");
    if let Some(e) = via_err {
        diag!("vyges-pad: {e}");
        return ExitCode::from(2);
    }
    let access_vias = (&bump_via, &pad_via);
    let width = opts.get("width").and_then(|v| v.parse::<f64>().ok()).unwrap_or(0.0);
    let spacing = opts.get("spacing").and_then(|v| v.parse::<f64>().ok()).unwrap_or(0.0);
    let to_dbu = |v: f64| (v * dbu as f64).round() as i32;
    let bloat = to_dbu(width) / 2 + to_dbu(spacing);

    // ⚠️ **The net list is resolved BEFORE the obstructions, because the obstructions depend on
    // it.** `populateObstructions(nets)` takes the nets being routed and treats their own
    // special wires differently from everyone else's.
    let mut nets: Vec<String> = Vec::new();
    if let Some(pats) = opts.get("nets") {
        let pats: Vec<String> = pats.split_whitespace().map(str::to_string).collect();
        nets = matching(&db.net_names(), &pats)
            .into_iter()
            .cloned()
            .collect();
    }
    let routing: std::collections::BTreeSet<String> = nets.iter().cloned().collect();

    // ⛔ **Order: targets, then obstructions, then the graph.** `route()` runs
    // `generateRoutingTargets` first, `populateObstructions(nets)` second — its last block reads
    // `routing_targets_` — and `makeGraph()` only after both. So the access vias' own enclosures
    // must be in the obstruction set before a single edge is filtered.
    //
    // ⚠️ Computed only when a via was actually named, so the ordinary case pays nothing for it.
    let via_targets: Vec<rdl::Target> = if bump_via.is_some() || pad_via.is_some() {
        nets.iter()
            .flat_map(|n| rdl_targets(&db, n, &layer, to_dbu(width), access_vias))
            .collect()
    } else {
        Vec::new()
    };

    // 🔑 **Two groups, kept in this order on purpose.** The instance-derived obstructions come
    // first because they are the only ones a terminal may be excused from: upstream records the
    // source object on each obstruction and the access-point filter excuses exactly
    // `std::get<3>(value) == target.terminal`. A special wire and a block obstruction are stored
    // with a null source, so they are never excused — see `access_own` below.
    let mut blockers = rdl_obstructions(&db, &layer, bloat);
    // ⚠️ The via enclosures join the EXCUSABLE group — they carry a source terminal and a bump must
    // be able to reach through its own.
    rdl_via_obstructions(
        &db, &via_targets, bloat, bump_via.is_some(), pad_via.is_some(), &mut blockers,
    );
    // 🔑 Everything pushed so far may be excused for its own terminal; nothing after may. Wire- and
    // block-derived obstructions carry upstream's `nullptr` source and are never excused.
    blockers.seal_excusable();
    rdl_wire_obstructions(&db, &layer, bloat, &routing, &mut blockers);
    let clear = rdl::edges_clear(&g, allow45, &|a, b| blockers.blocked(a, b));
    let mut target_report = String::new();
    let mut total_targets = 0usize;
    for n in &nets {
        let t = rdl_targets(&db, n, &layer, to_dbu(width), access_vias);
        let iterms: std::collections::BTreeSet<&String> =
            t.iter().map(|x| &x.terminal).collect();
        total_targets += t.len();
        target_report.push_str(&format!("{n} has {} targets\n", iterms.len()));
    }
    // The order routes would be attempted in, for checking the queue against the reference.
    if let Some(path) = opts.get("order-report") {
        let mut routes: Vec<rdl::Route> = Vec::new();
        let mut ties = 0usize;
        for (i, n) in nets.iter().enumerate() {
            let targets = rdl_targets(&db, n, &layer, to_dbu(width), access_vias);
            // One Dest per terminal for the ORDERING question, which is about terminals rather
            // than targets; the router itself keeps every target (see `access`).
            let mut seen = std::collections::BTreeSet::new();
            let mut dests = Vec::new();
            for t in &targets {
                if !seen.insert(t.terminal.clone()) {
                    continue;
                }
                let (inst, pin) = t.terminal.rsplit_once('/').unwrap_or(("", ""));
                let (inst, pin) = (inst.to_string(), pin.to_string());
                let cover = db.master_is_cover(&db.inst_get_master(&inst));
                // ⚠️ The ORDERING distance is measured between iterm bounding-box centres, which
                // span every layer's pin shapes — not between the routing layer's target centres.
                // The two coincide for a single-shape pin and diverge for a pad carrying several,
                // which reorders whole groups rather than individual routes.
                let bb = (
                    db.iterm_get_b_box_x_min(&inst, &pin),
                    db.iterm_get_b_box_y_min(&inst, &pin),
                    db.iterm_get_b_box_x_max(&inst, &pin),
                    db.iterm_get_b_box_y_max(&inst, &pin),
                );
                let iterm_id = db.iterm_id(&inst, &pin).unwrap_or(0) as u64;
                dests.push(rdl::Dest {
                    terminal: t.terminal.clone(),
                    instance: inst,
                    centre: ((bb.0 + bb.2) / 2, (bb.1 + bb.3) / 2),
                    cover,
                    // The database's own identifier. It settles more than half the ordering on
                    // this design, so a stand-in is not good enough.
                    id: iterm_id,
                });
            }
            // ⚠️ **The same two rules the router itself applies** — segments declared in ascending
            // iterm id, and the last one dropped on a net of nothing but bumps. This block builds
            // its own route list, so without them it reports an order the router does not use, and
            // the drift is silent: the report keeps printing and stops describing anything.
            let net_first = routes.len();
            let mut cover: Vec<rdl::Dest> = dests.iter().filter(|d| d.cover).cloned().collect();
            cover.sort_by_key(|d| d.id);
            for d in cover {
                let ordered = rdl::order_dests(&d.instance, d.centre, &dests);
                if ordered.is_empty() {
                    continue;
                }
                routes.push(rdl::Route {
                    source: d.terminal.clone(),
                    instance: d.instance.clone(),
                    centre: d.centre,
                    id: d.id,
                    dests: ordered,
                    next: 0,
                    priority: 0,
                    routed: false,
                    pending: true,
                    points: Vec::new(),
                    locked: false,
                    stubs: Vec::new(),
                });
            }
            let has_non_cover =
                routes[net_first..].iter().any(|r| r.dests.iter().any(|d| !d.cover));
            if !has_non_cover && routes.len() > net_first {
                routes.pop();
            }
        }
        // ⚠️ Count ties on the DISTANCE, not on the comparator's result. `precedes` settles a
        // distance tie by identifier and therefore never reports `Equal` — counting its `Equal`
        // results measures nothing and will report zero however many ties there are.
        {
            let mut keys: Vec<i64> = routes
                .iter()
                .filter(|r| r.priority == 0)
                .filter_map(|r| {
                    r.peek().map(|d| {
                        let (dx, dy) =
                            ((r.centre.0 - d.centre.0) as i64, (r.centre.1 - d.centre.1) as i64);
                        dx * dx + dy * dy
                    })
                })
                .collect();
            keys.sort_unstable();
            ties = keys.windows(2).filter(|w| w[0] == w[1]).count();
        }
        routes.sort_by(|a, b| a.precedes(b));
        // The reference logs TARGET centres, so report those rather than the ordering centres.
        let target_of: std::collections::HashMap<String, (i32, i32)> = nets
            .iter()
            .flat_map(|n| rdl_targets(&db, n, &layer, to_dbu(width), access_vias))
            .map(|t| (t.terminal, t.centre))
            .collect();
        let body: String = routes
            .iter()
            .take(300)
            .map(|r| {
                let d = r.peek().unwrap();
                let s = target_of.get(&r.source).copied().unwrap_or(r.centre);
                let t = target_of.get(&d.terminal).copied().unwrap_or(d.centre);
                format!("{} {} -> {} {}\n", s.0, s.1, t.0, t.1)
            })
            .collect();
        eprintln!("routes: {}  ordering ties hit: {ties}", routes.len());
        if let Err(e) = std::fs::write(path, body) {
            diag!("vyges-pad: cannot write {path}: {e}");
            return ExitCode::from(2);
        }
        return ExitCode::SUCCESS;
    }

    // A single route attempt, for checking the search against the reference's own path length.
    if let Some(spec) = opts.get("probe") {
        let n: Vec<i32> = spec.split_whitespace().filter_map(|t| t.parse().ok()).collect();
        let [sx, sy, tx, ty] = n[..] else {
            diag!("vyges-pad: --probe wants `sx sy tx ty`");
            return ExitCode::from(2);
        };
        let turn = opts.get("turn-penalty").and_then(|v| v.parse().ok()).unwrap_or(2.0f32);
        let mut graph = rdl::Graph::build(&g, &clear);
        // Graft both terminals onto the grid, as the reference does before each attempt.
        for centre in [(sx, sy), (tx, ty)] {
            let t = rdl::Target {
                terminal: String::new(),
                centre,
                shape: (centre.0, centre.1, centre.0, centre.1),
                access: Vec::new(),
                layer: layer.clone(),
            };
            let snaps = rdl::access_points(&g, &t, &blockers);
            rdl::insert_access(&mut graph, &g, centre, &snaps, allow45, &|a, b| {
                blockers.blocked(a, b)
            });
        }
        // ⛔ **Cost the reference's path in OUR graph**, rather than assuming the two are a tie.
        // `--path-cost` takes the other side's CORNERS, walks the tracks between them, and sums the
        // same edge weights the search uses — reporting any pair that is not an edge at all. Two
        // routes of equal length and equal turn count were *assumed* to cost the same; assuming is
        // how three earlier readings in this engine went wrong.
        if let Some(corners) = opts.get("path-cost") {
            let v: Vec<i32> = corners.split_whitespace().filter_map(|t| t.parse().ok()).collect();
            let pts: Vec<rdl::Point> = v.chunks(2).map(|c| (c[0], c[1])).collect();
            let mut walk: Vec<rdl::Point> = Vec::new();
            for w in pts.windows(2) {
                let (a, b) = (w[0], w[1]);
                walk.push(a);
                // ⚠️ Expand only along a line that IS a track. A run between a terminal centre
                // and its access point shares a coordinate but lies on no track, and the two are
                // joined by ONE access edge — walking tracks across it invents vertices.
                if a.0 == b.0 && g.x.binary_search(&a.0).is_ok() {
                    let mut ys: Vec<i32> =
                        g.y.iter().copied().filter(|&y| y > a.1.min(b.1) && y < a.1.max(b.1)).collect();
                    if a.1 > b.1 { ys.reverse(); }
                    walk.extend(ys.into_iter().map(|y| (a.0, y)));
                } else if a.1 == b.1 && g.y.binary_search(&a.1).is_ok() {
                    let mut xs: Vec<i32> =
                        g.x.iter().copied().filter(|&x| x > a.0.min(b.0) && x < a.0.max(b.0)).collect();
                    if a.0 > b.0 { xs.reverse(); }
                    walk.extend(xs.into_iter().map(|x| (x, a.1)));
                } else if let (Ok(ia), Ok(ja), Ok(ib), Ok(jb)) = (
                    g.x.binary_search(&a.0), g.y.binary_search(&a.1),
                    g.x.binary_search(&b.0), g.y.binary_search(&b.1),
                ) {
                    // ⚠️ A DIAGONAL run is several edges, not one: `makeGraph` joins (i, j) to
                    // (i±1, j±1) only from an even-even point, but the edges are undirected, so
                    // (i,j) -> (i+1,j+1) -> (i+2,j+2) chains through an odd-odd point using the
                    // edge the NEXT even-even point contributed. Step one grid index at a time.
                    let (dx, dy) = (ib as i64 - ia as i64, jb as i64 - ja as i64);
                    if dx.abs() == dy.abs() && dx != 0 {
                        let (sx, sy) = (dx.signum(), dy.signum());
                        for k in 1..dx.abs() {
                            let i = (ia as i64 + sx * k) as usize;
                            let j = (ja as i64 + sy * k) as usize;
                            walk.push((g.x[i], g.y[j]));
                        }
                    }
                }
            }
            walk.push(*pts.last().unwrap());
            let mut total: i64 = 0;
            let mut missing = 0;
            for pair in walk.windows(2) {
                let (Some(&i), Some(&j)) =
                    (graph.index.get(&pair[0]), graph.index.get(&pair[1]))
                else {
                    println!("MISSING VERTEX {:?} or {:?}", pair[0], pair[1]);
                    missing += 1;
                    continue;
                };
                match graph.weight_between(i, j) {
                    Some(w) => total += w,
                    None => {
                        println!("MISSING EDGE {:?} -> {:?}", pair[0], pair[1]);
                        missing += 1;
                    }
                }
            }
            println!("path-cost: {total} over {} segments, {missing} missing", walk.len() - 1);
        }
        let path = rdl::shortest_path(&graph, (sx, sy), (tx, ty), turn);
        println!("{{\"segments\": {}}}", path.len());
        {
            let mut total: i64 = 0;
            for pair in path.windows(2) {
                if let (Some(&i), Some(&j)) =
                    (graph.index.get(&pair[0]), graph.index.get(&pair[1]))
                {
                    total += graph.weight_between(i, j).unwrap_or(0);
                }
            }
            println!("ours-cost: {total} over {} segments", path.len().saturating_sub(1));
        }
        if opts.get("wires").is_some() {
            // The pin rectangles the two ends land on, so the end runs can reach into them.
            let shape_of = |c: (i32, i32)| {
                nets.iter()
                    .flat_map(|n| rdl_targets(&db, n, &layer, to_dbu(width), access_vias))
                    .find(|t| t.centre == c)
                    .map(|t| t.shape)
                    .unwrap_or((c.0, c.1, c.0, c.1))
            };
            let w = to_dbu(width);
            for piece in rdl::wires(&path, w, shape_of((sx, sy)), shape_of((tx, ty))) {
                match piece {
                    rdl::Wire::Straight(r) => {
                        println!("RECT {} {} {} {}", r.0, r.1, r.2, r.3)
                    }
                    rdl::Wire::Diagonal(a, b, w) => {
                        println!("DIAG {} {} {} {} {w}", a.0, a.1, b.0, b.1)
                    }
                }
            }
        }
        return ExitCode::SUCCESS;
    }
    // ⛔ **The GRID's coordinates, not its size.** The graph was checked against the reference by
    // COUNT — 140625 vertices, 245857 edges — and a count is not an identity: two grids of 375 x
    // 375 tracks agree on every number and can name different tracks. `makeGraph` thins the layer's
    // track grid with `pitch = width + spacing - 1` from `width / 2 + 1`, so an off-by-one anywhere
    // in that filter, or a different track list going into it, offsets every track and still counts
    // the same. Compare against the reference's own `Router_vertex` level-1 dump.
    if let Some(path) = opts.get("grid-report") {
        let mut body = String::new();
        for x in &g.x {
            body.push_str(&format!("x {x}\n"));
        }
        for y in &g.y {
            body.push_str(&format!("y {y}\n"));
        }
        if let Err(e) = std::fs::write(path, body) {
            diag!("vyges-pad: cannot write {path}: {e}");
            return ExitCode::from(2);
        }
    }
    // ⛔ **The EDGE SET, not the edge count.** 245857 edges on both sides was checked and is not
    // an identity either: the same number of edges can join different pairs. Each line is one
    // undirected edge with its endpoints in a canonical order and its weight, so the reference's
    // own `Router_edge` level-1 "Adding edge from (x, y) to (x, y) with weight w" dump can be
    // sorted and diffed against it directly.
    if let Some(path) = opts.get("edge-report") {
        let graph = rdl::Graph::build(&g, &clear);
        let mut lines: Vec<String> = Vec::new();
        for (u, out) in graph.adj.iter().enumerate() {
            for &(v, w) in out {
                if u >= v {
                    continue; // each undirected edge once
                }
                let (a, b) = (graph.points[u], graph.points[v]);
                lines.push(format!("{} {} {} {} {w}", a.0, a.1, b.0, b.1));
            }
        }
        lines.sort();
        if let Err(e) = std::fs::write(path, lines.join("\n") + "\n") {
            diag!("vyges-pad: cannot write {path}: {e}");
            return ExitCode::from(2);
        }
    }
    // ⛔ **Per-vertex ADJACENCY ORDER, for every vertex.** This was checked once, for a single
    // vertex, and found to be `[left, down, up, right]`. That is not enough: on an equal-cost tie
    // the winner is decided by which neighbour is relaxed and pushed FIRST, so the order has to
    // hold at every vertex, not at one. Upstream's order is the order edges were added to the
    // `boost::adjacency_list` — `add_edge(a, b)` appends to BOTH a's and b's out-edge list — so it
    // is `makeGraph`'s insertion order, recoverable from its `Router_edge` level-1 dump.
    //
    // ⚠️ Emitted in STORED order, never sorted. Sorting it would compare a different thing and
    // agree when the engine does not.
    if let Some(path) = opts.get("adj-report") {
        let graph = rdl::Graph::build(&g, &clear);
        let mut body = String::new();
        for (u, out) in graph.adj.iter().enumerate() {
            let p = graph.points[u];
            body.push_str(&format!("{} {}:", p.0, p.1));
            for &(v, _) in out {
                let q = graph.points[v];
                body.push_str(&format!(" {},{}", q.0, q.1));
            }
            body.push('\n');
        }
        if let Err(e) = std::fs::write(path, body) {
            diag!("vyges-pad: cannot write {path}: {e}");
            return ExitCode::from(2);
        }
    }
    if let Some(path) = opts.get("net-centre-report") {
        let mut body = String::new();
        for n in &nets {
            for t in rdl_targets(&db, n, &layer, to_dbu(width), access_vias) {
                body.push_str(&format!("{n} {} {} {}\n", t.centre.0, t.centre.1, t.terminal));
            }
        }
        if let Err(e) = std::fs::write(path, body) {
            diag!("vyges-pad: cannot write {path}: {e}");
            return ExitCode::from(2);
        }
    }
    if let Some(path) = opts.get("centre-report") {
        let mut all = std::collections::BTreeSet::new();
        for n in &nets {
            for t in rdl_targets(&db, n, &layer, to_dbu(width), access_vias) {
                all.insert(t.centre);
            }
        }
        let body: String =
            all.iter().map(|(x, y)| format!("{x} {y}\n")).collect();
        if let Err(e) = std::fs::write(path, body) {
            diag!("vyges-pad: cannot write {path}: {e}");
            return ExitCode::from(2);
        }
    }
    if let Some(path) = opts.get("target-report") {
        if let Err(e) = std::fs::write(path, &target_report) {
            diag!("vyges-pad: cannot write {path}: {e}");
            return ExitCode::from(2);
        }
    }

    let report = format!(
        "{{\n  \"tool\": \"vyges-pad\",\n  \"command\": \"rdl-grid\",\n  \"status\": \"ok\",\n  \
         \"vertices\": {},\n  \"edges\": {},\n  \"obstructions\": {},\n  \"nets\": {},\n  \
         \"targets\": {},\n  \"columns\": {},\n  \"rows\": {}\n}}",
        g.vertices(),
        clear.len(),
        blockers.len(),
        nets.len(),
        total_targets,
        g.x.len(),
        g.y.len(),
    );
    match opts.get("o") {
        Some(path) => {
            if let Err(e) = std::fs::write(path, format!("{report}\n")) {
                diag!("vyges-pad: cannot write {path}: {e}");
                return ExitCode::from(2);
            }
        }
        None => println!("{report}"),
    }
    if opts.get("grid-only").is_some() {
        return ExitCode::SUCCESS;
    }

    // ── The run itself ───────────────────────────────────────────────────────────────────────
    let turn = opts.get("turn-penalty").and_then(|v| v.parse().ok()).unwrap_or(2.0f32);
    let max_iters = opts.get("max-iterations").and_then(|v| v.parse().ok()).unwrap_or(10);
    let w = to_dbu(width);
    let sp = to_dbu(spacing);

    // 🔑 Keyed by terminal, but holding **every** target it has — the reference searches the cross
    // product of the two ends' targets, so all of them have to survive to the router.
    let mut access: std::collections::HashMap<String, (String, Vec<(rdl::Point, Vec<rdl::Point>)>)> =
        std::collections::HashMap::new();
    // ⚠️ Keyed by target CENTRE, not by terminal: with several targets on a pad, the shape a wire
    // must be clipped against is the one belonging to the target the router actually reached.
    let mut shape_of: std::collections::HashMap<rdl::Point, (i32, i32, i32, i32)> =
        std::collections::HashMap::new();
    // Which layer each target's pin metal is on, and whose terminal it is — `writeToDb` keys the
    // end-of-segment via off exactly this.
    let mut target_layer: std::collections::HashMap<rdl::Point, (String, String)> =
        std::collections::HashMap::new();
    let mut routes: Vec<rdl::Route> = Vec::new();

    for n in &nets {
        let targets = rdl_targets(&db, n, &layer, to_dbu(width), access_vias);
        let mut dests: Vec<rdl::Dest> = Vec::new();
        let mut seen = std::collections::BTreeSet::new();
        for t in &targets {
            let (inst, pin) = t.terminal.rsplit_once('/').unwrap_or(("", ""));
            let (inst, pin) = (inst.to_string(), pin.to_string());
            let snaps = rdl::access_points(&g, t, &blockers);
            // ⛔ …and then the terminal's own DIAGONAL pin edges. An octagonal pad's access line
            // may leave the target centre and cross a facet of the very pin it is reaching, which
            // the reference removes; the axis-aligned edges are skipped explicitly.
            let own_polygons: Vec<Vec<rdl::Point>> = db
                .iterm_pin_polygons(&t.terminal)
                .unwrap_or_default()
                .into_iter()
                .filter(|(l, _)| db.layer_name_by_number(*l) == layer)
                .map(|(_, pts)| pts)
                .collect();
            let snaps = rdl::snaps_clear_of_diagonal_pin_edges(t.centre, &snaps, &own_polygons);
            access
                .entry(t.terminal.clone())
                .or_insert_with(|| (n.clone(), Vec::new()))
                .1
                .push((t.centre, snaps));
            shape_of.insert(t.centre, t.shape);
            target_layer.insert(t.centre, (t.layer.clone(), t.terminal.clone()));
            if !seen.insert(t.terminal.clone()) {
                continue;
            }
            let bb = (
                db.iterm_get_b_box_x_min(&inst, &pin),
                db.iterm_get_b_box_y_min(&inst, &pin),
                db.iterm_get_b_box_x_max(&inst, &pin),
                db.iterm_get_b_box_y_max(&inst, &pin),
            );
            dests.push(rdl::Dest {
                terminal: t.terminal.clone(),
                instance: inst.clone(),
                centre: ((bb.0 + bb.2) / 2, (bb.1 + bb.3) / 2),
                cover: db.master_is_cover(&db.inst_get_master(&inst)),
                id: db.iterm_id(&inst, &pin).unwrap_or(0) as u64,
            });
        }
        // ⛔ **`cleanupTerminalAccessPoints`** — a snap point two of a terminal's own targets both
        // claim is kept only on the target whose CENTRE is closest to it, and erased from the
        // rest. A target left with no access point at all is then dropped entirely.
        //
        // ⚠️ The reference sorts the contenders by distance with a **stable** sort, so an exact tie
        // keeps the target that was generated first — which, after `compareRouteTargets`, means the
        // one lower in centre order.
        for (_, targets) in access.values_mut() {
            let mut claims: std::collections::BTreeMap<rdl::Point, Vec<usize>> = Default::default();
            for (i, (_, snaps)) in targets.iter().enumerate() {
                for &snap in snaps {
                    claims.entry(snap).or_default().push(i);
                }
            }
            for (snap, mut owners) in claims {
                if owners.len() < 2 {
                    continue;
                }
                owners.sort_by_key(|&i| rdl::distance(snap, targets[i].0));
                for &loser in &owners[1..] {
                    targets[loser].1.retain(|&p| p != snap);
                }
            }
            targets.retain(|(_, snaps)| !snaps.is_empty());
        }

        // 🔑 **Segments are declared in ascending ITERM ID order.** `buildIntialRouteSet` walks
        // `routing_targets_[net]`, an `odb::PtrMap` — which is a `std::map` keyed by
        // `ODBPtrLess`, i.e. `compare_by_id`. Taking the net's terminals in database-list order
        // instead gives the same segments in a different sequence, and since nothing ever
        // reorders `RDLNet::segments_`, that sequence is what the DEF is written in.
        let net_first = routes.len();
        let mut cover: Vec<rdl::Dest> = dests.iter().filter(|d| d.cover).cloned().collect();
        cover.sort_by_key(|d| d.id);
        for d in cover {
            let ordered = rdl::order_dests(&d.instance, d.centre, &dests);
            if ordered.is_empty() {
                continue;
            }
            routes.push(rdl::Route {
                source: d.terminal.clone(),
                instance: d.instance.clone(),
                centre: d.centre,
                id: d.id,
                dests: ordered,
                next: 0,
                priority: 0,
                routed: false,
                pending: true,
                points: Vec::new(),
                locked: false,
                stubs: Vec::new(),
            });
        }
        // ⛔ **`RDLNet::finalizeSegments` — a net of nothing but bumps routes N-1 segments.**
        // If no segment has a non-cover destination, the LAST one is dropped outright, *"otherwise
        // we route the same cover more than once"*. Keeping it does not add a wire: the duplicate
        // is skipped as already-served, but it may be the one that routes FIRST, and the pair is
        // then drawn from the other end — the same five wires in reverse. That is what
        // `rdl_route_bump_to_bump_only` was showing on 14 of its 16 nets.
        //
        // ⚠️ The test is over each segment's DESTINATIONS, not its source, and the segment removed
        // is the last declared — which, after the id sort above, is the highest iterm id.
        let has_non_cover =
            routes[net_first..].iter().any(|r| r.dests.iter().any(|d| !d.cover));
        if !has_non_cover && routes.len() > net_first {
            routes.pop();
        }
    }
    // ⛔ **`RDLSegment::preprocess`** — `route()` runs this between `buildIntialRouteSet()` and
    // filling the queue, so a segment it marks routed is **never attempted**:
    //
    // ```text
    // buildIntialRouteSet();
    // for route: for segment:  segment->preprocess(layer_, logger_);
    // ...
    // for route: for segment:  if (!segment->isRouted()) route_queue.push(segment.get());
    // ```
    //
    // Two rules, in order, over `iterms_geoms` — an `odb::PtrMap`, so **ascending iterm id**, and
    // it returns on the FIRST destination that matches:
    //   1. the shapes already interact -> locked, and **no wire of any kind** is written;
    //   2. they interact once bloated by the LAYER's spacing -> locked, with **stubs** bridging
    //      the gap instead of a route.
    //
    // ⚠️ `min_dist` is `layer->getSpacing()`, the layer's own rule — not the command's `-spacing`.
    //
    // 🔑 The geometry is BOUND, not reimplemented: `interact` is touch connectivity, so two shapes
    // sharing an edge with zero gap interact while their intersection is empty. See
    // `vyges_opendb::rdl_preprocess` and `vyges-tools-opendb/tests/rdl_preprocess.rs`.
    {
        let min_dist = db.layer_get_spacing(&layer);
        let boxes = |term: &str| -> Vec<(i32, i32, i32, i32)> {
            let Some((inst, pin)) = term.rsplit_once('/') else { return Vec::new() };
            db.iterm_pin_boxes(inst, pin)
                .into_iter()
                .filter(|b| !b.is_via && db.layer_name_by_number(b.layer) == layer)
                .map(|b| (b.x0, b.y0, b.x1, b.y1))
                .collect()
        };
        for r in routes.iter_mut() {
            let source = boxes(&r.source);
            // ⚠️ `preprocess` returns early when the source has no shape on the layer at all.
            if source.is_empty() {
                continue;
            }
            let mut by_id: Vec<&rdl::Dest> = r.dests.iter().collect();
            by_id.sort_by_key(|d| d.id);
            for d in by_id {
                let dest = boxes(&d.terminal);
                if dest.is_empty() {
                    break; // the reference returns outright when a destination has no shape here
                }
                let Ok((verdict, stubs)) = vyges_opendb::rdl_preprocess(&source, &dest, min_dist)
                else {
                    break;
                };
                if verdict == 0 {
                    continue;
                }
                r.locked = true;
                r.routed = true; // `setRouted()` — so it is neither queued nor reported failed
                r.stubs = stubs;
                // ⚠️ Point `next` past the destination that matched, because everything downstream
                // reads the pair a route settled on as `dests[next - 1]` — that is how
                // `updateRoute` registers a locked segment's terminals.
                if let Some(k) = r.dests.iter().position(|x| x.terminal == d.terminal) {
                    r.next = k + 1;
                }
                if std::env::var("VYGES_PAD_TRACE").is_ok() {
                    eprintln!("preprocess lock {} -> {} verdict {verdict} stubs {}",
                              r.source, d.terminal, r.stubs.len());
                }
                break;
            }
        }
    }

    // The access lines themselves: one line per `centre -> snap` pair. `populateTerminalAccessPoints`
    // tests every one of these against the grid edges it crosses, and this dumps them so that test
    // can be reproduced outside the engine before it is built into it.
    if let Some(path) = opts.get("access-report") {
        let mut body = String::new();
        for (term, (_net, targets)) in access.iter() {
            for (centre, snaps) in targets {
                for s in snaps {
                    body.push_str(&format!("{term} {} {} {} {}\n", centre.0, centre.1, s.0, s.1));
                }
            }
        }
        if let Err(e) = std::fs::write(path, body) {
            diag!("vyges-pad: cannot write {path}: {e}");
            return ExitCode::from(2);
        }
    }

    let mut graph = rdl::Graph::build(&g, &clear);
    info!(5, "Routing {} nets", nets.len());
    let done =
        rdl::route_all(
            &mut graph,
            &g,
            &mut routes,
            &access,
            w,
            sp,
            turn,
            max_iters,
            opts.get("rebuild-each").map(|_| clear.as_slice()),
            allow45,
            &|a, b| blockers.blocked(a, b),
        );
    for &(k, routed, total) in &done.progress {
        info!(37, "End of routing iteration {k}: {:.1}% complete", 100.0 * routed as f64 / total as f64);
    }

    if !opts.dry_run {
        let applied = (|| -> Result<(), String> {
            // The reference replaces its own previous result and leaves fixed wires alone.
            for net in done.paths.iter().map(|(n, ..)| n.clone()).collect::<std::collections::BTreeSet<_>>() {
                db.clear_routed_swires(&net).map_err(|e| format!("{net}: {e}"))?;
            }
            // ⛔ **Stubs are written in SEGMENT DECLARATION ORDER, interleaved with the routes.**
            // `writeToDb` runs per segment over `routes_`, and a locked segment still reaches it:
            // with `source == nullptr && target == nullptr` it returns early **unless `stubs` is
            // non-empty**, in which case it creates that segment's own `dbSWire` and writes the
            // stub rectangles into it and nothing else. So a stub segment occupies its place in
            // the swire sequence, and an overlapping one occupies none at all.
            //
            // ⚠️ `done.paths` is already in declaration order and a locked route falls out of it
            // (its `next` is 0), so walking `routes` and consuming `paths` in step reproduces the
            // interleaving without a second ordering rule.
            let mut path_iter = done.paths.iter().peekable();
            for r in routes.iter() {
                if r.locked {
                    if r.stubs.is_empty() {
                        continue; // shapes overlap: no swire, no wire
                    }
                    let Some((net, _)) = access.get(&r.source) else { continue };
                    make_special(&mut db, net)?;
                    db.new_swire(net, opts.get("fixed").is_some())
                        .map_err(|e| format!("{net}: {e}"))?;
                    for &stub in &r.stubs {
                        db.add_swire_box(net, &layer, stub, opts.get("fixed").is_some())
                            .map_err(|e| format!("cannot write a stub on {net}: {e}"))?;
                    }
                    continue;
                }
                let Some((net, _src, _dst, path)) = path_iter.next_if(|p| p.1 == r.source) else {
                    continue;
                };
                // ⚠️ The shapes to clip against are the ones of the targets the router actually
                // reached — the path's own endpoints — not the terminal's first target.
                let s = path.first().and_then(|p| shape_of.get(p)).copied().unwrap_or_default();
                let t = path.last().and_then(|p| shape_of.get(p)).copied().unwrap_or_default();
                make_special(&mut db, net)?;
                // ⛔ **One `dbSWire` per SEGMENT, not per net.** `writeToDb` calls
                // `dbSWire::create` on every call, so a routed net ends up holding one swire per
                // segment. The grouping is visible in the DEF — each swire prints its own status
                // keyword and its remaining wires print `NEW` — so writing everything into a
                // single swire emits a different file for identical geometry.
                db.new_swire(net, opts.get("fixed").is_some())
                    .map_err(|e| format!("{net}: {e}"))?;
                // ⛔ **Vias LAST, after the route's wires** — `writeToDb` emits them at the very
                // end of the segment, once per end whose target sits on the other layer.
                let end_via = |c: Option<&rdl::Point>| -> Option<(rdl::Point, String)> {
                    let c = *c?;
                    let (tl, term) = target_layer.get(&c)?;
                    if *tl == layer {
                        return None;
                    }
                    let (inst, _) = term.rsplit_once('/')?;
                    let cover = db.master_is_cover(&db.inst_get_master(inst));
                    let v = if cover { bump_via.as_ref() } else { pad_via.as_ref() }?;
                    Some((c, v.1.clone()))
                };
                let vias: Vec<(rdl::Point, String)> =
                    [end_via(path.first()), end_via(path.last())].into_iter().flatten().collect();
                for piece in rdl::wires(path, w, s, t) {
                    // ⛔ **BOTH kinds, and a diagonal is not a rectangle.** The reference writes an
                    // axis-aligned run as a bounding box and a 45 through a different
                    // `dbSBox::create` overload taking the segment's two RAW ENDPOINTS plus the
                    // width — the bbox it computes for the straight case is discarded on that
                    // branch, and no end-point correction is applied (`RDLRouter::writeToDb`).
                    //
                    // ⚠️ This was `if let Wire::Straight(r)` with no else, so every diagonal fell
                    // out silently: measured 2026-09-01, all five `-allow45` cases emitted ZERO
                    // diagonal wires against the reference's 388 on `rdl_route_45` alone. The
                    // straight pieces either side of a dropped diagonal do not meet, so the net
                    // was left DISCONNECTED rather than merely short of metal.
                    match piece {
                        rdl::Wire::Straight(r) => db
                            .add_swire_box(net, &layer, r, opts.get("fixed").is_some())
                            .map_err(|e| format!("cannot write a wire on {net}: {e}"))?,
                        rdl::Wire::Diagonal(a, b, dw) => db
                            .add_swire_octilinear(
                                net, &layer, a, b, dw,
                                opts.get("fixed").is_some(), "IOWIRE",
                            )
                            .map_err(|e| format!("cannot write a 45 wire on {net}: {e}"))?,
                    }
                }
                for (at, v) in vias {
                    db.add_swire_via(net, &v, at, opts.get("fixed").is_some(), "IOWIRE")
                        .map_err(|e| format!("cannot write an access via on {net}: {e}"))?;
                }
            }
            Ok(())
        })();
        if let Err(e) = applied {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    }

    if let Some(path) = opts.get("attempt-report") {
        let body: String = done
            .log
            .iter()
            .map(|(src, dst, s, t, n)| {
                format!("{src} -> {dst} ({} {}) ({} {}) {n}\n", s.0, s.1, t.0, t.1)
            })
            .collect();
        if let Err(e) = std::fs::write(path, body) {
            diag!("vyges-pad: cannot write {path}: {e}");
            return ExitCode::from(2);
        }
    }
    let made: Vec<String> =
        done.paths.iter().map(|(n, s, d, _)| format!("{n}: {s} -> {d}")).collect();
    eprintln!(
        "routes {} of {}, {} attempts, {} iterations",
        done.paths.len(),
        routes.len(),
        done.attempts,
        done.iterations
    );
    // ⛔ **`reportFailedRoutes` then PAD-0007.** The count is of NETS with at least one failed
    // segment, not of segments, and a segment whose own bump was reached by some OTHER route does
    // not count — `getFailedRoutes` exempts it through `success_covers`, which is exactly what
    // `rdl::failed_routes` already applies for rip-up.
    //
    // ⚠️ The database is written FIRST and the error raised after, so the wires that did route are
    // kept. `rdl_route_max_iterations` is upstream's own test of this path: it `catch`es the
    // failure and asserts the message is PAD-0007, which is why it ships no DEF golden.
    //
    // PAD-0006 lists them first: the nets by id, each net's failed terminals by id, and per
    // terminal the destinations it is not connected to through any chain of routes, the first five
    // named — from exactly five on, `, ... (N possible terminals)`.
    let mut failed_nets: std::collections::BTreeMap<(u32, &str), std::collections::BTreeMap<u64, usize>> =
        Default::default();
    for i in rdl::failed_routes(&routes) {
        let Some((net, _)) = access.get(&routes[i].source) else { continue };
        let id = db.net_id(net).unwrap_or(u32::MAX);
        failed_nets.entry((id, net.as_str())).or_default().insert(routes[i].id, i);
    }
    let failure = (!failed_nets.is_empty()).then(|| {
        let pairs = rdl::routed_pairs(&routes);
        warning!(6, "Failed to route the following {} nets:", failed_nets.len());
        for ((_, net), segments) in &failed_nets {
            log_message(Level::Report, 0, format!("  {net}"));
            for &i in segments.values() {
                let r = &routes[i];
                let unrouted: Vec<&str> = r
                    .dests
                    .iter()
                    .map(|d| d.terminal.as_str())
                    .filter(|t| !rdl::is_routed(&pairs, &r.source, t))
                    .collect();
                let named = unrouted.iter().take(5).copied().collect::<Vec<_>>().join(", ");
                let line = if unrouted.len() < 5 {
                    format!("    {} -> {named}", r.source)
                } else {
                    format!("    {} -> {named}, ... ({} possible terminals)", r.source, unrouted.len())
                };
                log_message(Level::Report, 0, line);
            }
        }
        log_message(Level::Error, 7, format!("Failed to route {} nets.", failed_nets.len()));
        format!("failed to route {} nets", failed_nets.len())
    });
    finish_report(&opts, &mut db, "rdl-route", &made, &done.failed, failure)
}

/// **B1** — assign a net to a bump.
fn assign_io_bump(args: &[String]) -> ExitCode {
    let (opts, mut db) = match open(args) {
        Ok(v) => v,
        Err(code) => return code,
    };

    let prepared = (|| -> Result<(String, String, Vec<BumpTerm>, Rect, Option<String>), String> {
        let bump = opts.need("bump")?.to_string();
        let net = opts.need("net")?.to_string();
        if db.net_get_sig_type(&net).is_empty() && db.net_get_i_term_count(&net) == 0 {
            // A net that exists has a signal type; one that does not would be created silently.
            return Err(format!("no net named `{net}` in this design"));
        }
        let master = db.inst_get_master(&bump);
        if master.is_empty() {
            return Err(format!("no instance named `{bump}` in this design"));
        }
        let class = db.master_get_type(&master).unwrap_or_default();
        if !is_bump_master(&class) {
            return Err(format!("{bump} is a `{class}` cell, not a bump"));
        }

        let terms = db
            .master_get_m_terms(&master)
            .into_iter()
            .map(|term| {
                let shapes = db
                    .mterm_pin_boxes(&master, &term)
                    .unwrap_or_default()
                    .into_iter()
                    .map(|(l, x0, y0, x1, y1)| {
                        let name = db.layer_name_by_number(l);
                        let level = db.layer_get_routing_level(&name);
                        (name, level, (x0, y0, x1, y1))
                    })
                    .collect();
                let n = db.iterm_get_net(&bump, &term);
                BumpTerm { name: term, net: (!n.is_empty()).then_some(n), shapes }
            })
            .collect();

        let (mw, mh) = master_size(&db, &master)
            .map_err(|e| format!("cannot measure master `{master}`: {e}"))?;
        Ok((bump, net, terms, (0, 0, mw, mh), opts.get("terminal").map(str::to_string)))
    })();

    let (bump, net, terms, master_box, terminal) = match prepared {
        Ok(v) => v,
        Err(e) => {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    };

    // ⚠️ `-dont_route` and `-terminal` are mutually exclusive in the reference, and both feed
    // `ICeWall::routing_map_` — which is a MEMBER OF THE COMMAND OBJECT, not database state.
    //
    // ⛔ **An earlier version of this comment said "with no router here, `--dont-route` records
    // intent and changes nothing". There is a router here now** (`rdl-route`), and the second half
    // is still true only of the DATABASE: upstream's `-dont_route` writes nothing either, so this
    // command is faithful. What it cannot do is carry the intent forward, because every command
    // here is a separate process and the database is the only channel there is.
    //
    // ⚠️ So `rdl-route` will route a bump upstream would have left alone — measured on
    // `rdl_route_assignments`, 43 attempts against the reference's 34 in one process. Upstream has
    // the same hole across its own `write_db`, which is why this is declared in the descriptor
    // rather than refused: refusing it would fail cases where the database effect really is nil.
    if opts.get("dont-route").is_some() && terminal.is_some() {
        diag!("vyges-pad: --dont-route and --terminal cannot be used together");
        return ExitCode::from(2);
    }

    let term_state = terminal.as_ref().and_then(|t| {
        t.rsplit_once('/').map(|(i, p)| {
            let n = db.iterm_get_net(i, p);
            (t.as_str(), (!n.is_empty()).then_some(n))
        })
    });
    let plan = match assign(
        &terms,
        &net,
        master_box,
        term_state.as_ref().map(|(t, n)| (*t, n.as_deref())),
    ) {
        Ok(v) => v,
        Err(AssignRefused::WrongNet { terminal, net: other }) => {
            diag!("vyges-pad: {terminal} is connected to {other}, not to {net}");
            return ExitCode::from(2);
        }
    };

    if !opts.dry_run {
        let applied = (|| -> Result<(), String> {
            for term in &plan.connect {
                db.connect(&bump, term, &net)
                    .map_err(|e| format!("cannot connect {bump}/{term} to {net}: {e}"))?;
            }
            if let Some(t) = &plan.terminal {
                let (i, p) = t.rsplit_once('/').ok_or_else(|| format!("{t} is not inst/pin"))?;
                db.connect(i, p, &net).map_err(|e| format!("cannot connect {t} to {net}: {e}"))?;
            }
            if let Some((layer, rect)) = &plan.bterm {
                let orient = Orient::parse(&db.inst_get_orient(&bump)).unwrap_or(Orient::R0);
                let origin = (db.inst_get_origin_x(&bump), db.inst_get_origin_y(&bump));
                make_bterm(&mut db, &net, layer, pin_shape(*rect, orient, origin))?;
            }
            Ok(())
        })();
        if let Err(e) = applied {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    }

    let mut made: Vec<String> = plan.connect.iter().map(|t| format!("{bump}/{t} -> {net}")).collect();
    if let Some(t) = &plan.terminal {
        made.push(format!("{t} -> {net}"));
    }
    finish_report(&opts, &mut db, "bump-assignment", &made, &[], None)
}

/// **T1** — give each named pad terminal a block terminal on the die's top routing layer.
fn place_io_terminals(args: &[String]) -> ExitCode {
    let (opts, mut db) = match open(args) {
        Ok(v) => v,
        Err(code) => return code,
    };
    let allow_lower = opts.get("allow-non-top-layer").is_some();

    let patterns: Vec<String> = match opts.need("pins") {
        Ok(v) => v.split_whitespace().map(str::to_string).collect(),
        Err(e) => {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    };

    // The technology's topmost routing layer, which is where a terminal belongs.
    let top_level = db.tech_get_routing_layer_count();
    let top_layer = (0..db.tech_get_layer_count())
        .map(|i| db.layer_name_by_number(i as i64))
        .find(|n| db.layer_get_routing_level(n) == top_level)
        .unwrap_or_default();

    // Every `<instance>/<terminal>` in the design, so the patterns can be matched against it.
    let mut named = Vec::new();
    for inst in db.inst_names() {
        for term in db.master_get_m_terms(&db.inst_get_master(&inst)) {
            named.push(format!("{inst}/{term}"));
        }
    }
    let chosen: Vec<String> = matching(&named, &patterns).into_iter().cloned().collect();
    if chosen.is_empty() {
        diag!("vyges-pad: no terminals matched {}", patterns.join(" "));
        return ExitCode::from(2);
    }

    let mut made = Vec::new();
    for id in &chosen {
        let Some((inst, term)) = id.rsplit_once('/') else { continue };
        let net = db.iterm_get_net(inst, term);
        // ⚠️ Three quiet skips, all deliberate: an unconnected terminal has no net to bring out,
        // a floating instance has no settled position, and a cell that is not a PAD is not on the
        // boundary at all.
        if net.is_empty()
            || !matches!(db.inst_get_placement_status(inst).as_str(), "FIRM" | "LOCKED" | "COVER")
            || !db.master_is_pad(&db.inst_get_master(inst))
        {
            continue;
        }

        let master = db.inst_get_master(inst);
        let pins: Vec<(String, i32, Rect)> = db
            .mterm_pin_boxes(&master, term)
            .unwrap_or_default()
            .into_iter()
            .map(|(layer, x0, y0, x1, y1)| {
                let name = db.layer_name_by_number(layer);
                let level = db.layer_get_routing_level(&name);
                (name, level, (x0, y0, x1, y1))
            })
            .collect();
        let Some((layer, rect)) = bond_shape(&pins) else {
            diag!("vyges-pad: {inst}/{term} has no shape to make a terminal from");
            return ExitCode::from(2);
        };
        if !allow_lower && layer != top_layer {
            diag!(
                "vyges-pad: {inst}/{term} has no shape on {top_layer}, only on {layer}"
            );
            return ExitCode::from(2);
        }

        let orient = Orient::parse(&db.inst_get_orient(inst)).unwrap_or(Orient::R0);
        let origin = (db.inst_get_origin_x(inst), db.inst_get_origin_y(inst));
        if !opts.dry_run {
            if let Err(e) = make_bterm(&mut db, &net, &layer, pin_shape(rect, orient, origin)) {
                diag!("vyges-pad: {e}");
                return ExitCode::from(2);
            }
        }
        made.push(format!("{id} -> {net}"));
    }
    finish_report(&opts, &mut db, "io-terminals", &made, &[], None)
}

/// **F2** — pack the gaps in one row with filler cells.
fn place_io_fill(args: &[String]) -> ExitCode {
    let (opts, mut db) = match open(args) {
        Ok(v) => v,
        Err(code) => return code,
    };

    let setup = (|| -> Result<(Track, Vec<Filler>), String> {
        let row_name = opts.need("row")?;
        let row = read_row(&db, row_name).ok_or_else(|| format!("no row `{row_name}`"))?;
        let edge = row.edge().ok_or_else(|| format!("{row_name} is not a recognized IO row"))?;
        let site = db.row_get_site(row_name);
        let track = Track {
            site_width: db.site_get_width(&site).min(db.site_get_height(&site)),
            row,
            edge,
        };

        let overlapping: Vec<String> = opts
            .get("permit-overlaps")
            .unwrap_or_default()
            .split_whitespace()
            .map(str::to_string)
            .collect();
        let mut fillers = Vec::new();
        for master in opts.need("masters")?.split_whitespace() {
            let (w, h) = master_size(&db, master)
                .map_err(|e| format!("cannot measure master `{master}`: {e}"))?;
            fillers.push(Filler {
                master: master.to_string(),
                // Along the row, after the row's own orientation.
                width: vyges_pad::pad_width(&track, (w, h)),
                overlapping: overlapping.iter().any(|m| m == master),
            });
        }
        Ok((track, fillers))
    })();

    let (track, fillers) = match setup {
        Ok(v) => v,
        Err(e) => {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    };

    // What is already in this row: fixed, non-cover cells that overlap it.
    let occupied: Vec<(i32, i32)> = db
        .inst_names()
        .iter()
        .filter(|n| {
            matches!(db.inst_get_placement_status(n).as_str(), "FIRM" | "LOCKED" | "COVER")
                && !db.master_is_cover(&db.inst_get_master(n))
        })
        .filter_map(|n| db.inst_bbox(n).ok())
        .filter_map(|b| match b[..] {
            [x0, y0, x1, y1] => Some((x0, y0, x1, y1)),
            _ => None,
        })
        .filter(|&b| intersects(b, track.row.bbox))
        .map(|b| track.along(b))
        .collect();

    let planned = fill_row(
        &track.row.name,
        track.along(track.row.bbox),
        &occupied,
        track.start(),
        track.site_width,
        &|at| track.snap_to_site(at),
        &fillers,
    );
    let planned = match planned {
        Ok(v) => v,
        Err(Unfilled::Ragged { span }) => {
            diag!(
                "vyges-pad: filling {} from {} to {} would leave a gap",
                track.row.name, span.0, span.1
            );
            return ExitCode::from(2);
        }
        Err(Unfilled::Short { span }) => {
            diag!(
                "vyges-pad: cannot fill {} from {} to {} with the given cells",
                track.row.name, span.0, span.1
            );
            return ExitCode::from(2);
        }
    };

    let mut placed = Vec::new();
    for cell in &planned {
        let (w, h) = match master_size(&db, &cell.master) {
            Ok(v) => v,
            Err(e) => {
                diag!("vyges-pad: {e}");
                return ExitCode::from(2);
            }
        };
        let index = track.snap_to_site(cell.at);
        let (x, y, orient) = place_in_row(index, &track.row, track.edge, w, h, Orient::R0);
        let p = Placement { name: cell.name.clone(), master: cell.master.clone(), x, y, orient };
        if !opts.dry_run {
            if let Err(e) = commit(&mut db, &p, true) {
                diag!("vyges-pad: {e}");
                return ExitCode::from(2);
            }
        }
        placed.push(p);
    }
    finish(&opts, &mut db, "io-fill", &placed, &[])
}

/// **D3** — a bond pad on top of every selected pad.
fn place_bondpad(args: &[String]) -> ExitCode {
    let (opts, mut db) = match open(args) {
        Ok(v) => v,
        Err(code) => return code,
    };
    let dbu = db.dbu_per_micron();

    let setup = (|| -> Result<(String, String, Rect, (i32, i32), Orient, String), String> {
        let bond = opts.need("bond")?.to_string();
        let class = db.master_get_type(&bond).unwrap_or_default();
        if class.is_empty() {
            return Err(format!("no master named `{bond}` in this design"));
        }
        if !is_bond_master(&class) {
            return Err(format!("{bond} is `{class}`, not a COVER cell"));
        }

        // The bond layer: the highest routing layer the master puts a pin on.
        let mut pins = Vec::new();
        for term in db.master_get_m_terms(&bond) {
            for (layer, x0, y0, x1, y1) in db.mterm_pin_boxes(&bond, &term).unwrap_or_default() {
                let name = db.layer_name_by_number(layer);
                let level = db.layer_get_routing_level(&name);
                pins.push((name, level, (x0, y0, x1, y1)));
            }
        }
        let (layer, rect) =
            bond_shape(&pins).ok_or_else(|| format!("cannot find the top layer of {bond}"))?;

        let offset = match opts.get("offset") {
            None => (0, 0),
            Some(v) => {
                let n: Vec<f64> = v.split_whitespace().filter_map(|t| t.parse().ok()).collect();
                match n[..] {
                    [x, y] => ((x * dbu as f64).round() as i32, (y * dbu as f64).round() as i32),
                    _ => return Err("--offset must be specified as `x y`".into()),
                }
            }
        };
        let rotation = rotation(&opts, "rotation")?;
        let prefix = opts.get("prefix").unwrap_or(vyges_pad::bond::DEFAULT_PREFIX).to_string();
        Ok((bond, layer, rect, offset, rotation, prefix))
    })();

    let (bond, layer, bond_rect, offset, rotation, prefix) = match setup {
        Ok(v) => v,
        Err(e) => {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    };

    let patterns: Vec<String> = match opts.need("insts") {
        Ok(v) => v.split_whitespace().map(str::to_string).collect(),
        Err(e) => {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    };
    let all = db.inst_names();
    let chosen: Vec<String> = matching(&all, &patterns).into_iter().cloned().collect();
    if chosen.is_empty() {
        diag!("vyges-pad: no instances matched {}", patterns.join(" "));
        return ExitCode::from(2);
    }

    let mut placed = Vec::new();
    let mut wired: Vec<(String, String, String)> = Vec::new(); // (bond inst, term, net)
    for pad in &chosen {
        // ⚠️ Only a FIXED pad gets a bond pad. One still floating has no settled place to sit on.
        if !matches!(db.inst_get_placement_status(pad).as_str(), "FIRM" | "LOCKED" | "COVER") {
            continue;
        }
        let pad_orient = Orient::parse(&db.inst_get_orient(pad)).unwrap_or(Orient::R0);
        let origin = (db.inst_get_origin_x(pad), db.inst_get_origin_y(pad));
        let b = bond_place(pad, origin, pad_orient, &bond, offset, rotation, &prefix);

        if !opts.dry_run {
            let made = (|| -> Result<(), String> {
                db.create_inst(&b.master, &b.name).map_err(|e| format!("{}: {e}", b.name))?;
                db.inst_set_orient(&b.name, &format!("{:?}", b.orient))
                    .map_err(|e| format!("{}: {e}", b.name))?;
                // ⚠️ `set_origin`, not `set_location`: the reference sets the transform origin, and
                // the two differ for every orientation but R0.
                db.inst_set_origin(&b.name, b.origin.0, b.origin.1)
                    .map_err(|e| format!("{}: {e}", b.name))?;
                db.inst_set_placement_status(&b.name, "FIRM")
                    .map_err(|e| format!("{}: {e}", b.name))
            })();
            if let Err(e) = made {
                diag!("vyges-pad: cannot create {e}");
                return ExitCode::from(2);
            }
            for (term, net) in touching_nets(&db, pad, &b.name) {
                wired.push((b.name.clone(), term, net));
            }
        }
        placed.push(Placement {
            name: b.name,
            master: b.master,
            x: b.origin.0,
            y: b.origin.1,
            orient: b.orient,
        });
    }

    if !opts.dry_run {
        let joined = (|| -> Result<(), String> {
            for (inst, term, net) in &wired {
                db.connect(inst, term, net)
                    .map_err(|e| format!("cannot connect {inst}/{term} to {net}: {e}"))?;
                // The shape that makes this net reachable from outside the die, placed by the
                // bond pad's OWN transform -- orientation and origin, not its bounding box.
                let orient = Orient::parse(&db.inst_get_orient(inst)).unwrap_or(Orient::R0);
                let origin = (db.inst_get_origin_x(inst), db.inst_get_origin_y(inst));
                let shape = pin_shape(bond_rect, orient, origin);
                make_bterm(&mut db, net, &layer, shape)?;
            }
            Ok(())
        })();
        if let Err(e) = joined {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    }
    finish(&opts, &mut db, "bondpad", &placed, &[])
}

/// The nets a bond pad picks up from the pad underneath it, by terminals that touch.
fn touching_nets(db: &Db, pad: &str, bond: &str) -> Vec<(String, String)> {
    let (Some(a), Some(b)) = (read_inst(db, pad), read_inst(db, bond)) else {
        return Vec::new();
    };
    touching_terms(&a, &b)
        .into_iter()
        .filter_map(|(i, j)| {
            // The net comes from the PAD's terminal; the bond pad is what joins it.
            a.terms[i].net.clone().map(|net| (b.terms[j].name.clone(), net))
        })
        .collect()
}

/// **D5** — give a net a block terminal shape, making one if the net has none.
///
/// ℹ️ The create-a-terminal path is not exercised by any reference case: every net that reaches
/// here already has one. It is implemented rather than left to fail, and said to be untested.
fn make_bterm(db: &mut Db, net: &str, layer: &str, shape: Rect) -> Result<(), String> {
    let mut bterm = db.net_get1st_b_term(net);
    if bterm.is_empty() {
        warning!(33, "Could not find a block terminal associated with net: \"{net}\", creating now.");
        db.create_bterm(net, net).map_err(|e| format!("cannot make a terminal for {net}: {e}"))?;
        bterm = db.net_get1st_b_term(net);
    }
    let sig = db.net_get_sig_type(net);
    db.bterm_set_sig_type(&bterm, &sig).map_err(|e| format!("cannot type {bterm}: {e}"))?;
    let idx = db
        .create_bterm_pin(&bterm, layer, shape)
        .map_err(|e| format!("cannot add a pin to {bterm}: {e}"))?;
    db.bpin_set_placement_status(&bterm, idx, "FIRM")
        .map_err(|e| format!("cannot fix {bterm} pin {idx}: {e}"))?;
    let um = |v: i32| v as f64 / db.dbu_per_micron() as f64;
    info!(116, "Creating terminal for {bterm} on {layer} at ({:.3}um, {:.3}um) - ({:.3}um, {:.3}um)",
          um(shape.0), um(shape.1), um(shape.2), um(shape.3));
    // ⚠️ The reference makes the net special here, inside this step, not at the call site. Both
    // callers depend on it happening.
    make_special(db, net)
}

/// **A4** — wire the ring by abutment.
fn connect_ring(args: &[String]) -> ExitCode {
    let (opts, mut db) = match open(args) {
        Ok(v) => v,
        Err(code) => return code,
    };

    let insts = pad_insts(&db);
    let plan = match connect_by_abutment(&insts, &|n| db.net_get_i_term_count(n) + db.net_get_b_term_count(n)) {
        Ok(p) => p,
        Err(c) => {
            diag!(
                "vyges-pad: {}/{} ({}) and {}/{} ({}) are touching but on different nets",
                insts[c.a.0].name,
                insts[c.a.0].terms[c.a.1].name,
                c.net_a,
                insts[c.b.0].name,
                insts[c.b.0].terms[c.b.1].name,
                c.net_b
            );
            return ExitCode::from(2);
        }
    };

    if !opts.dry_run {
        let apply = (|| -> Result<(), String> {
            for net in &plan.destroy {
                db.destroy_net(net).map_err(|e| format!("cannot remove {net}: {e}"))?;
            }
            for net in &plan.create {
                db.create_net(net).map_err(|e| format!("cannot create {net}: {e}"))?;
            }
            for ((i, t), net) in &plan.connect {
                let (inst, term) = (&insts[*i].name, &insts[*i].terms[*t].name);
                db.connect(inst, term, net)
                    .map_err(|e| format!("cannot connect {inst}/{term} to {net}: {e}"))?;
            }
            for net in &plan.special {
                make_special(&mut db, net)?;
            }
            Ok(())
        })();
        if let Err(e) = apply {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    }

    let touched: Vec<String> = plan
        .connect
        .iter()
        .map(|((i, t), net)| format!("{}/{} -> {net}", insts[*i].name, insts[*i].terms[*t].name))
        .collect();
    finish_report(&opts, &mut db, "abutment", &touched, &plan.destroy, None)
}

/// Marks an error as "this engine does not implement that", which exits 3 rather than 2.
///
/// A caller can then tell a feature that is missing from a design that is wrong — a distinction
/// worth an exit code, because the two want opposite responses.
const UNSUPPORTED: &str = "not implemented: ";

/// **X1** — refuse an option the reference has and this engine does not, **by name**.
///
/// ⛔ [`parse_opts`] accepts ANY `--option value` as a key/value pair and never checks that
/// anything reads it, so an option nobody implements is stored, ignored, and the command reports
/// success. Asking `rdl-route` for `--pad-via` produced a route with no via, no warning and
/// exit 0 — neither a refusal nor a declared limit.
///
/// 🔑 The rule: **honour it or refuse it, never answer differently in silence.** Exit 3, so a
/// caller can tell a missing feature from a broken design.
fn refuse_unimplemented(opts: &Opts, unimplemented: &[(&str, &str)]) -> Option<ExitCode> {
    for (name, why) in unimplemented {
        if opts.get(name).is_some() {
            return Some(unsupported_or_error(&format!("{UNSUPPORTED}--{name}: {why}")));
        }
    }
    None
}

fn unsupported_or_error(message: &str) -> ExitCode {
    diag!("vyges-pad: {message}");
    ExitCode::from(if message.starts_with(UNSUPPORTED) { 3 } else { 2 })
}

/// The bumps each pad shares a **non-supply** net with, in terminal id order.
///
/// ⚠️ Supply nets are skipped: a pad and a bump both on `VDD` meet through the power grid, and
/// aligning to that would drag the whole row onto the power bumps.
fn bump_pads(db: &Db, track: &Track, pads: &[Pad]) -> Vec<BumpPad> {
    pads.iter()
        .map(|p| {
            let mut bumps: Vec<Bump> = Vec::new();
            for iterm in db.inst_get_i_terms(&p.name) {
                let Some((_, pin)) = iterm.rsplit_once('/') else { continue };
                let net = db.iterm_get_net(&p.name, pin);
                if net.is_empty()
                    || matches!(db.net_get_sig_type(&net).as_str(), "POWER" | "GROUND")
                {
                    continue;
                }
                for other in db.net_get_i_terms(&net) {
                    let Some((owner, opin)) = other.rsplit_once('/') else { continue };
                    if !db.master_is_cover(&db.inst_get_master(owner)) {
                        continue;
                    }
                    let bb = (
                        db.iterm_get_b_box_x_min(owner, opin),
                        db.iterm_get_b_box_y_min(owner, opin),
                        db.iterm_get_b_box_x_max(owner, opin),
                        db.iterm_get_b_box_y_max(owner, opin),
                    );
                    bumps.push(Bump {
                        terminal: other.clone(),
                        centre: ((bb.0 + bb.2) / 2, (bb.1 + bb.3) / 2),
                        id: db.iterm_id(owner, opin).unwrap_or(0) as u64,
                    });
                }
            }
            bumps.sort_by_key(|b| b.id);
            bumps.dedup_by_key(|b| b.terminal.clone());
            BumpPad {
                name: p.name.clone(),
                id: db.inst_id(&p.name).unwrap_or(0) as u64,
                width: vyges_pad::pad_width(track, p.size),
                bumps,
            }
        })
        .collect()
}

/// Put the algorithm's last positions into the design, unchecked and marked `PLACED`.
///
/// ⚠️ **Unchecked on purpose.** The reference's intermediate placement passes `check = false`: these
/// are working positions, not a result, and some of them overlap by construction. Running the
/// conflict test here would refuse the very state the algorithm needs to record.
fn write_intermediate(db: &mut Db, track: &Track, positions: &[(String, i32)]) {
    for (name, along) in positions {
        let master = db.inst_get_master(name);
        let Ok((w, h)) = master_size(db, &master) else { continue };
        let (x, y, orient) =
            place_in_row(track.snap_to_site(*along), &track.row, track.edge, w, h, Orient::R0);
        let p = Placement { name: name.clone(), master, x, y, orient };
        if commit(db, &p, false).is_ok() {
            let _ = db.inst_set_placement_status(name, "PLACED");
        }
    }
}

/// **SP1-SP8** — place a row by spreading pads out from where their bumps want them.
#[allow(clippy::too_many_arguments)]
fn place_force_directed(
    track: &Track,
    pads: &[Pad],
    aligned: &[BumpPad],
    conflict: &mut dyn FnMut(&str, Rect, Orient) -> Option<vyges_pad::Refusal>,
    conflict_probe: &dyn Fn(&str, Rect) -> Option<Rect>,
    settled: &mut dyn FnMut(&Placement),
    // Where each pad stood when the algorithm last had an opinion, finished or not.
    //
    // ⚠️ The reference writes these to the database **as it runs**, so a run that errors leaves the
    // pads where the algorithm had them, marked `PLACED` rather than `FIRM`. Nothing in our
    // algorithm reads an instance's position back from the database — the conflict test works from
    // a list we maintain — so collecting them and applying them at the end is observationally the
    // same, without threading a mutable database through every closure.
    intermediate: &mut Vec<(String, i32)>,
) -> Result<Vec<Placement>, Refused> {
    use vyges_pad::spread::{forces, ideal_position, spread_pass, Anchor, DAMPER, MAX_ITERATIONS};
    let horizontal = track.horizontal();
    let row = (track.start(), track.end());
    let along = |c: (i32, i32)| if horizontal { c.0 } else { c.1 };

    let snap = |p: i32| track.index_to_pos(track.snap_to_site(p));
    // What **this** pad, centred here, would run into — as an extent along the row.
    //
    // ⚠️ Per pad, not one probe for the row. Pads differ in width and each is excused its own
    // metal, so asking on another pad's behalf gives an obstruction that is the wrong size and in
    // the wrong place, and the jump logic then aims at a gap that is not there.
    let blocked = |i: usize, centre: i32| -> Option<(i32, i32)> {
        let pad = &pads[i];
        let (w, h) = pad.size;
        let (dx, dy) = oriented_size(w, h, track.row.orient);
        let (half_x, half_y) = (dx / 2, dy / 2);
        let bbox = if horizontal {
            (centre - half_x, track.row.bbox.1, centre + half_x, track.row.bbox.1 + dy)
        } else {
            (track.row.bbox.0, centre - half_y, track.row.bbox.0 + dx, centre + half_y)
        };
        conflict_probe(&pad.name, bbox).map(|r| if horizontal { (r.0, r.2) } else { (r.1, r.3) })
    };

    // ── Ideal positions, then a start for pads that serve no bump ───────────────────────────
    let mut ideals: Vec<Option<i32>> = Vec::with_capacity(pads.len());
    for (i, a) in aligned.iter().enumerate() {
        let centres: Vec<i32> = a.bumps.iter().map(|b| along(b.centre)).collect();
        // ⚠️ The ideal is **legalised as it is computed**, not later. A mean of two bump centres
        // can land squarely on an obstruction, and every stage after this takes it as the thing to
        // pull towards. Legalising only at the end asks the spread to undo a target it was told to
        // aim at.
        ideals.push(ideal_position(&centres).map(|m| {
            let half = vyges_pad::pad_width(track, pads[i].size) / 2;
            vyges_pad::spread::nearest_legal(m, blocked(i, m), half, row)
        }));
    }
    // The unbumped pads interpolated between the anchors (row ends inset by half each pad's width,
    // as in the reference: everything in this stage is a centre coordinate).
    let widths: Vec<i32> = aligned.iter().map(|a| a.width).collect();
    let targets = vyges_pad::spread::start_positions(&ideals, &widths, row);


    // ── Restore order along the row ──────────────────────────────────────────────────────────
    let mut ordered = targets.clone();
    let mut weights = vec![1.0f32; ordered.len()];
    let legalise = |i: usize, pos: i32| {
        let half = vyges_pad::pad_width(track, pads[i].size) / 2;
        // ⚠️ Bounded by the row **inset by half this pad's width**, because these are centres. The
        // raw row edge leaves a pad hanging half its width past the end — and on a fully blocked
        // row, where every pad is pushed to the far side, that is every pad in the row.
        vyges_pad::spread::nearest_legal(pos, blocked(i, pos), half, row)
            .clamp(row.0 + half, row.1 - half)
    };
    for _ in 0..ordered.len() {
        if !vyges_pad::spread::pool_round(&mut ordered, &mut weights, &legalise) {
            break;
        }
    }

    // ── Spread until nothing overlaps ────────────────────────────────────────────────────────
    let site = track.site_width.max(1);
    // ⚠️ Anchors start **snapped to a site**. The regression works in continuous coordinates and
    // the spread moves in whole sites, so an unsnapped start leaves every position permanently
    // offset by a fraction of a site — small enough to look like rounding, large enough to put a
    // pad on the wrong side of an obstruction edge.
    let mut anchors: Vec<Anchor> = ordered
        .iter()
        .zip(aligned)
        .map(|(&pos, a)| Anchor::at(snap(pos - a.width / 2), a.width))
        .collect();
    // ⚠️ A trace in the reference's own shape, so the two can be diffed line for line rather than
    // reasoned about. This is the facility that closed the RDL attempt-order question.
    let watched = std::env::var("VYGES_PAD_TRACE").ok();
    // Only a pad that serves a bump is pulled toward its target by the spring.
    let pulled: Vec<bool> = ideals.iter().map(Option::is_some).collect();
    let mut iterations = 0;
    let mut still_overlapping = !anchors.is_empty();
    let mut stalled = None;
    for k in 0..MAX_ITERATIONS {
        let (spring, repel) = forces(k);
        let names = &pads;
        let w = watched.clone();
        let mut watch = |i: usize, from: i32, to: i32, lo: i32, hi: i32| {
            if let Some(name) = &w {
                if names[i].name == *name && from != to {
                    eprintln!("{k} / {name}: {from} -> {to} ({lo}, {from}, {hi})");
                }
            }
        };
        let before: Vec<i32> = anchors.iter().map(|a| a.centre).collect();
        let more = spread_pass(
            &mut anchors, &ordered, &pulled, row, spring, repel, DAMPER, site, &snap, &blocked, &mut watch,
        );
        iterations = k + 1;
        still_overlapping = more;
        if !more {
            break;
        }
        if vyges_pad::spread::stalled_pass(&before, &anchors, k).is_err() {
            stalled = Some(k);
            break;
        }
    }
    if let Some(name) = &watched {
        if let Some(i) = pads.iter().position(|p| p.name == *name) {
            eprintln!("final / {name}: centre {} after {iterations} iterations", anchors[i].centre);
            eprintln!("target / {name}: pooled {} (ideal {})", ordered[i], targets[i]);
        }
    }

    // The last positions the algorithm settled on, recorded before any of them is checked.
    intermediate.clear();
    for (i, a) in anchors.iter().enumerate() {
        intermediate.push((pads[i].name.clone(), a.min));
    }

    // The positions are written (above) before a row whose spread never cleared is refused.
    if let Some(iteration) = stalled {
        return Err(Refused::Stalled { iteration });
    }
    vyges_pad::spread::spread_outcome(still_overlapping, &track.row.name)?;

    // ── Commit ───────────────────────────────────────────────────────────────────────────────
    let mut out = Vec::new();
    for (i, a) in anchors.iter().enumerate() {
        // ⚠️ Placed with shifting DISALLOWED: the spreading stage is what resolves overlap, and a
        // placer that also shifts here would hide a spread that had not converged.
        let p = place_one(
            track,
            track.snap_to_site(a.min),
            &pads[i],
            Orient::R0,
            false,
            false,
            conflict,
        )?;
        settled(&p);
        out.push(p);
    }
    Ok(out)
}

/// **BA1-BA5** — place a row so its pads sit under the bumps they serve.
fn place_bump_aligned(
    track: &Track,
    pads: &[Pad],
    aligned: &[BumpPad],
    conflict: &mut dyn FnMut(&str, Rect, Orient) -> Option<vyges_pad::Refusal>,
    settled: &mut dyn FnMut(&Placement),
) -> Result<Vec<Placement>, Refused> {
    let horizontal = track.horizontal();
    let bbox = track.row.bbox;
    let row_centre = ((bbox.0 + bbox.2) / 2, (bbox.1 + bbox.3) / 2);
    let total: i32 = aligned.iter().map(|p| p.width).sum();
    let mut budget = track.width() - total;
    let mut offset = track.start();
    let mut out = Vec::new();
    let mut k = 0usize;

    // ⚠️ Shaped like the reference's own `Place` debug output so the two can be diffed line for
    // line. Set `VYGES_PAD_TRACE=*` and run the reference with `-debug PAD Place 1`.
    let trace = std::env::var("VYGES_PAD_TRACE").is_ok_and(|v| v == "*");

    while k < pads.len() {
        let group = alignment_group(aligned, k, offset, row_centre, horizontal);
        if trace {
            eprintln!("Pad group size {}", group.len());
        }
        // A pad with no bump simply takes the next place going.
        let wanted: Vec<(usize, i32)> = if group.is_empty() {
            vec![(k, 0)]
        } else {
            group_positions(aligned, &group, horizontal)
        };
        let step = wanted.len();
        for (i, want) in wanted {
            let (at, left) = travel(offset, want, budget);
            budget = left;
            if trace {
                eprintln!(
                    "Placing {} at {}um with a remaining spare gap {}um (want {}, offset {})",
                    pads[i].name, at, budget, want, offset
                );
            }
            let p = place_one(
                track,
                track.snap_to_site(at),
                &pads[i],
                Orient::R0,
                false,
                true,
                conflict,
            )?;
            settled(&p);
            // ⚠️ The cursor follows where the pad actually LANDED, unlike the uniform placer's
            // ideal cursor: an aligned row is a chain, and a pad that slid moves its successors.
            let (_, end) = track.along((p.x, p.y, p.x + 1, p.y + 1));
            offset = end.max(at) + vyges_pad::pad_width(track, pads[i].size);
            out.push(p);
        }
        k += step.max(1);
    }
    Ok(out)
}

/// **P5** — spread a list of pads along one side of the ring.
fn place_pads(args: &[String]) -> ExitCode {
    let (opts, mut db) = match open(args) {
        Ok(v) => v,
        Err(code) => return code,
    };

    let prepared = (|| -> Result<(Track, Vec<Pad>, Option<i32>), String> {
        let row_name = opts.need("row")?;
        let row = read_row(&db, row_name).ok_or_else(|| format!("no row `{row_name}`"))?;
        let edge = row.edge().ok_or_else(|| format!("{row_name} is not a recognized IO row"))?;
        let site = db.row_get_site(row_name);
        let track = Track {
            site_width: db.site_get_width(&site).min(db.site_get_height(&site)),
            row,
            edge,
        };

        let names: Vec<String> =
            opts.need("insts")?.split_whitespace().map(str::to_string).collect();
        if names.is_empty() {
            return Err("place-pads requires a list of instances".into());
        }
        let mut pads = Vec::new();
        for name in names {
            let master = db.inst_get_master(&name);
            if master.is_empty() {
                return Err(format!("no instance named `{name}` in this design"));
            }
            let size = master_size(&db, &master)
                .map_err(|e| format!("cannot measure master `{master}`: {e}"))?;
            pads.push(Pad { name, master, size });
        }

        // The strategy. ⚠️ `bump_aligned` is the DEFAULT once any pad connects to a bump, and
        // degrades to uniform when none do — which is why a case that asks for it by name can
        // still be a uniform case. Anything that genuinely needs a different placer is refused
        // rather than quietly placed by this one.
        let mode = opts.get("mode").unwrap_or("default");
        let connected = pads.iter().any(|p| connects_to_a_bump(&db, &p.name));
        let max_spacing = match (mode, connected) {
            ("uniform", _) | ("default", false) => None,
            ("linear", _) => Some(0),
            ("bump_aligned", false) => {
                diag!("vyges-pad: no pad connects to a bump, placing uniformly instead");
                None
            }
            ("default" | "bump_aligned", true) => Some(i32::MIN), // marker: bump-aligned
            // The force-directed placer. ⚠️ Named `placer`, and not an annealer: no RNG.
            ("placer", _) => Some(i32::MIN + 1),
            (other, _) => return Err(format!("`{other}` is not a placement mode")),
        };

        if let Err((total, room)) = fits(&track, &pads) {
            return Err(format!(
                "the pads total {total} units and {} has room for {room}",
                track.row.name
            ));
        }
        Ok((track, pads, max_spacing))
    })();

    let (track, pads, max_spacing) = match prepared {
        Ok(v) => v,
        Err(e) => return unsupported_or_error(&e),
    };

    // ⚠️ Everything already in the way, once -- **and each pad joins the list as it lands**. A pad
    // that had to slide is an obstruction to the pads after it, so leaving this out places the
    // first shifted pad correctly and then walks the rest straight through it.
    let mut start = blockers(&db, "");
    start.retain(|b| intersects(b.bbox, track.row.bbox) || !b.by_box);
    let fixed = std::cell::RefCell::new(start);
    let stops = blockages(&db);
    let shapes_at = |name: &str, bbox: (i32, i32, i32, i32), orient: Orient| {
        let master = db.inst_get_master(name);
        let shapes = cell_shapes(&db, name, &master, orient, (bbox.0, bbox.1));
        let outline = cell_outline(&db, &shapes);
        (shapes, outline)
    };
    let trace_checks = std::env::var("VYGES_PAD_TRACE").is_ok_and(|v| v == "*");
    let mut conflict = |name: &str, bbox: (i32, i32, i32, i32), orient: Orient| {
        let (shapes, outline) = shapes_at(name, bbox, orient);
        let out = refuse(name, bbox, &outline, &shapes, &fixed.borrow(), &stops, &|l| {
            db.layer_get_spacing(l)
        });
        if trace_checks {
            if let Some(r) = &out {
                eprintln!("  {name} at {bbox:?} blocked: {:?} by {:?}", r.reason, r.blocker);
            }
        }
        out
    };
    let mut settle = |p: &Placement| {
        let (dx, dy) = oriented_size_of(&db, &p.master, p.orient);
        let bbox = (p.x, p.y, p.x + dx, p.y + dy);
        let (_, outline) = shapes_at(&p.name, bbox, p.orient);
        // A pad is not a cover cell: it blocks by box and outline only. See `blockers`.
        fixed.borrow_mut().push(Blocker {
            name: p.name.clone(),
            bbox,
            outline,
            by_box: true,
            shapes: Vec::new(),
        });
    };
    let mut intermediate: Vec<(String, i32)> = Vec::new();
    // ⚠️ `i32::MIN` is the marker set above for bump-aligned mode, not a spacing.
    let result = if max_spacing == Some(i32::MIN + 1) {
        let aligned = bump_pads(&db, &track, &pads);
        {
            // ⚠️ The row's own orientation, not `R0`. A pad in a side row is turned, and asking
            // where its metal would be if it were NOT turned puts every shape in the wrong place —
            // so the probe reports clear ground, the spread walks onto an obstruction, and the
            // final placement refuses a position the placer itself chose.
            let probe_orient = track.row.orient;
            let probe = |name: &str, bbox: (i32, i32, i32, i32)| {
                let (shapes, outline) = shapes_at(name, bbox, probe_orient);
                refuse(name, bbox, &outline, &shapes, &fixed.borrow(), &stops, &|l| {
                    db.layer_get_spacing(l)
                })
                // ⚠️ The blocker's own rectangle. See `Refusal::blocker`: the intersection would
                // bound every jump by the pad's own width.
                .map(|r| r.blocker)
            };
            place_force_directed(
                &track, &pads, &aligned, &mut conflict, &probe, &mut settle, &mut intermediate,
            )
        }
    } else if max_spacing == Some(i32::MIN) {
        let aligned = bump_pads(&db, &track, &pads);
        place_bump_aligned(&track, &pads, &aligned, &mut conflict, &mut settle)
    } else {
        place_uniform(&track, &pads, max_spacing, &mut conflict, &mut settle)
    };

    let placed = match result {
        Ok(v) => v,
        Err(Refused::OutOfRow { name, at }) => {
            write_intermediate(&mut db, &track, &intermediate);
            let _ = finish(&opts, &mut db, "pads", &[], &[]);
            diag!("vyges-pad: {name} at {at:?} does not fit inside {}", track.row.name);
            return ExitCode::from(2);
        }
        Err(Refused::Stalled { iteration }) => {
            write_intermediate(&mut db, &track, &intermediate);
            let _ = finish(&opts, &mut db, "pads", &[], &[]);
            log_message(Level::Error, 47, format!("Pad placement unable to legalize pads after {iteration} iterations."));
            return ExitCode::from(2);
        }
        Err(Refused::Unconverged { row, iterations }) => {
            write_intermediate(&mut db, &track, &intermediate);
            let _ = finish(&opts, &mut db, "pads", &[], &[]);
            log_message(Level::Error, 126, format!("Pad placement unable to remove pad overlaps in {row} after {iterations} iterations."));
            return ExitCode::from(2);
        }
        Err(Refused::Blocked { name, at, why }) => {
            // ⚠️ The design is written out even though the command failed. The reference leaves its
            // pads wherever the algorithm had them, marked `PLACED`, and a case that expects the
            // failure compares exactly that. Discarding the work on error leaves the design
            // untouched, which is a different — and less useful — answer.
            write_intermediate(&mut db, &track, &intermediate);
            let _ = finish(&opts, &mut db, "pads", &[], &[]);
            diag!(
                "vyges-pad: cannot place {name} at {at:?}: {:?} overlapping {:?}",
                why.reason, why.overlap
            );
            return ExitCode::from(2);
        }
    };

    if !opts.dry_run {
        for p in &placed {
            if let Err(e) = commit(&mut db, p, false) {
                diag!("vyges-pad: {e}");
                return ExitCode::from(2);
            }
        }
    }
    info!(41, "Placed {} pads in {}.", pads.len(), track.row.name);
    finish(&opts, &mut db, "pads", &placed, &[])
}

/// Does this pad share a non-supply net with a bump?
///
/// ⚠️ Supply nets do not count: a pad and a bump on `VDD` are expected to meet through the power
/// grid, and treating that as an alignment request would align the whole ring to the power bumps.
fn connects_to_a_bump(db: &Db, inst: &str) -> bool {
    for iterm in db.inst_get_i_terms(inst) {
        // ⚠️ An iterm reads `<instance>/<terminal>`, and the accessors below want the TERMINAL on
        // its own. Passing the whole string as the terminal matches nothing, returns no net, and
        // reports "no pad connects to a bump" for every design — a check that can only fail one
        // way, whose failure looks exactly like a correct negative answer.
        let Some((_, pin)) = iterm.rsplit_once('/') else { continue };
        let net = db.iterm_get_net(inst, pin);
        if net.is_empty() || matches!(db.net_get_sig_type(&net).as_str(), "POWER" | "GROUND") {
            continue;
        }
        for term in db.net_get_i_terms(&net) {
            // ⚠️ Split on the LAST slash: an iterm reads `<instance>/<pin>` and an instance name
            // can itself be hierarchical.
            let Some((owner, _)) = term.rsplit_once('/') else { continue };
            if db.master_is_cover(&db.inst_get_master(owner)) {
                return true;
            }
        }
    }
    false
}

/// **U1** — a grid of bumps over the die.
fn make_io_bump_array(args: &[String]) -> ExitCode {
    let (opts, mut db) = match open(args) {
        Ok(v) => v,
        Err(code) => return code,
    };
    let dbu = db.dbu_per_micron();

    let built = (|| -> Result<Vec<Placement>, String> {
        let master = opts.need("bump")?.to_string();
        // The reference refuses anything that is not a bump, rather than placing it on the cover
        // layer and leaving the surprise for whoever reads the result.
        let class = db.master_get_type(&master).unwrap_or_default();
        if class.is_empty() {
            return Err(format!("no master named `{master}` in this design"));
        }
        if !is_bump_master(&class) {
            return Err(format!("{master} is `{class}`, not a COVER BUMP"));
        }

        // ⚠️ The two look alike and are not: an origin must be a PAIR, while a pitch may be a
        // single value meaning the same spacing on both axes. The reference rejects `-origin 200`
        // and accepts `-pitch 200`, and has a distinct diagnostic for each.
        let nums = |key: &str| -> Result<Vec<f64>, String> {
            Ok(opts
                .need(key)?
                .split_whitespace()
                .filter_map(|t| t.parse::<f64>().ok())
                .collect())
        };
        let um = |v: f64| (v * dbu as f64).round() as i32;
        let origin = match nums("origin")?[..] {
            [x, y] => (x, y),
            _ => return Err("--origin must be specified as `x y`".into()),
        };
        let pitch = match nums("pitch")?[..] {
            [d] => (d, d),                   // one pitch means the same on both axes
            [dx, dy] => (dx, dy),
            _ => return Err("--pitch must be specified as `deltax deltay` or `delta`".into()),
        };
        let count = |key: &str| -> Result<i32, String> {
            opts.need(key)?.parse().map_err(|_| format!("--{key} wants a whole number"))
        };

        Ok(bumps(&Array {
            master,
            prefix: opts.get("prefix").unwrap_or(DEFAULT_PREFIX).to_string(),
            origin: (um(origin.0), um(origin.1)),
            rows: count("rows")?,
            columns: count("columns")?,
            pitch: (um(pitch.0), um(pitch.1)),
        }))
    })();

    let placed = match built {
        Ok(v) => v,
        Err(e) => {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    };
    if !opts.dry_run {
        for p in &placed {
            if let Err(e) = commit(&mut db, p, true) {
                diag!("vyges-pad: {e}");
                return ExitCode::from(2);
            }
        }
    }
    finish(&opts, &mut db, "bump-array", &placed, &[])
}

/// **U3** — take bumps back out, one instance or a whole master's worth.
///
/// ⚠️ Guarded by the same master-type check as creation, and for the same reason: `remove_io_bump`
/// names an instance, and without the guard a mistyped name that happens to hit a real cell would
/// delete a pad or a macro instead of a bump.
fn remove_io_bump(args: &[String], whole_array: bool) -> ExitCode {
    let (opts, mut db) = match open(args) {
        Ok(v) => v,
        Err(code) => return code,
    };

    let chosen = (|| -> Result<Vec<String>, String> {
        if whole_array {
            let master = opts.need("bump")?;
            let class = db.master_get_type(master).unwrap_or_default();
            if class.is_empty() {
                return Err(format!("no master named `{master}` in this design"));
            }
            if !is_bump_master(&class) {
                return Err(format!("{master} is `{class}`, not a COVER BUMP"));
            }
            Ok(db.inst_names().into_iter().filter(|i| db.inst_master(i) == master).collect())
        } else {
            let inst = opts.need("inst")?.to_string();
            let master = db.inst_master(&inst);
            if master.is_empty() {
                return Err(format!("no instance named `{inst}` in this design"));
            }
            let class = db.master_get_type(&master).unwrap_or_default();
            if !is_bump_master(&class) {
                return Err(format!("{inst} is a `{class}` cell, not a bump"));
            }
            Ok(vec![inst])
        }
    })();

    let chosen = match chosen {
        Ok(v) => v,
        Err(e) => {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    };
    if !opts.dry_run {
        for inst in &chosen {
            if let Err(e) = db.destroy_inst(inst) {
                diag!("vyges-pad: cannot remove {inst}: {e}");
                return ExitCode::from(2);
            }
        }
    }
    // Reported as `skipped` -- the field for instances named but not placed by this run.
    finish(&opts, &mut db, "bump-removal", &[], &chosen)
}

fn make_io_sites(args: &[String]) -> ExitCode {
    let opts = match parse_opts(args) {
        Ok(o) => o,
        Err(e) => {
            diag!("vyges-pad: {e}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };

    let mut db = match Db::open(&opts.odb) {
        Ok(d) => d,
        Err(e) => {
            diag!("vyges-pad: cannot read {}: {e}", opts.odb);
            return ExitCode::from(2);
        }
    };
    let dbu = db.dbu_per_micron();
    if dbu <= 0 {
        diag!("vyges-pad: no DBU scale");
        return ExitCode::from(2);
    }

    let built = (|| -> Result<Vec<Row>, String> {
        let hor_name = opts.need("horizontal-site")?.to_string();
        let ver_name = opts.need("vertical-site")?.to_string();
        let cor_name = opts.need("corner-site")?.to_string();
        let offset_um: f64 = opts
            .need("offset")?
            .parse()
            .map_err(|_| "--offset wants a number of microns".to_string())?;
        let offset = (offset_um * dbu as f64).round() as i32;

        let horizontal = site(&db, &hor_name)?;
        let vertical = site(&db, &ver_name)?;
        let corner = site(&db, &cor_name)?;

        let ring_index: i32 = match opts.get("ring-index") {
            None => -1,
            Some(v) => v.parse().map_err(|_| "--ring-index wants a whole number".to_string())?,
        };

        let die = (
            db.block_get_die_area_x_min(),
            db.block_get_die_area_y_min(),
            db.block_get_die_area_x_max(),
            db.block_get_die_area_y_max(),
        );

        Ok(make_rows(
            die,
            &horizontal,
            &vertical,
            &corner,
            Offsets { west: offset, north: offset, east: offset, south: offset },
            Rotations {
                horizontal: rotation(&opts, "rotation-horizontal")?,
                vertical: rotation(&opts, "rotation-vertical")?,
                corner: rotation(&opts, "rotation-corner")?,
            },
            ring_index,
            // The reference compares the two SITE OBJECTS. A name resolves to one site, so
            // comparing the names given is the same test at this level — and it is the test, not
            // a comparison of their sizes, which are equal in the case that distinguishes them.
            hor_name == ver_name,
        ))
    })();

    let rows = match built {
        Ok(r) => r,
        Err(e) => {
            diag!("vyges-pad: {e}");
            return ExitCode::from(2);
        }
    };

    // A ring with no sites on an edge is not a ring; say so rather than writing a broken one.
    let empty: Vec<&Row> = rows.iter().filter(|r| r.sites <= 0).collect();

    if !opts.dry_run && empty.is_empty() {
        for r in &rows {
            if let Err(e) = db.create_row(
                &r.name,
                &r.site,
                r.x,
                r.y,
                &format!("{:?}", r.orient),
                def_dir(r.dir),
                r.sites,
                r.pitch,
            ) {
                diag!("vyges-pad: cannot create row {}: {e}", r.name);
                return ExitCode::from(2);
            }
        }
        let out_odb = opts.get("out-odb").unwrap_or(&opts.odb);
        if let Err(e) = db.write(out_odb) {
            diag!("vyges-pad: cannot write {out_odb}: {e}");
            return ExitCode::from(2);
        }
        if let Some(p) = opts.get("out-def") {
            if let Err(e) = db.write_def(p) {
                diag!("vyges-pad: cannot write {p}: {e}");
                return ExitCode::from(2);
            }
        }
    }

    emit_events(&rows, &empty);
    let report = report_json(&rows, &empty, dbu);
    match opts.get("o") {
        Some(path) => {
            if let Err(e) = std::fs::write(path, format!("{report}\n")) {
                diag!("vyges-pad: cannot write {path}: {e}");
                return ExitCode::from(2);
            }
        }
        None => println!("{report}"),
    }

    if empty.is_empty() {
        ExitCode::SUCCESS
    } else {
        ExitCode::from(1)
    }
}

fn report_json(rows: &[Row], empty: &[&Row], dbu: i32) -> String {
    let list = rows
        .iter()
        .map(|r| {
            format!(
                "    {{\"name\": \"{}\", \"site\": \"{}\", \"x\": {}, \"y\": {}, \
                 \"orient\": \"{:?}\", \"direction\": \"{}\", \"sites\": {}, \"pitch\": {}}}",
                r.name,
                r.site,
                r.x,
                r.y,
                r.orient,
                def_dir(r.dir),
                r.sites,
                r.pitch
            )
        })
        .collect::<Vec<_>>()
        .join(",\n");
    format!(
        "{{\n  \"tool\": \"vyges-pad\",\n  \"status\": \"{}\",\n  \"dbu_per_micron\": {dbu},\n  \
         \"rows_total\": {},\n  \"rows\": [\n{list}\n  ]\n}}",
        if empty.is_empty() { "ok" } else { "refused" },
        rows.len(),
    )
}

fn emit_events(rows: &[Row], empty: &[&Row]) {
    use vyges_events::{Event, Severity};
    for r in empty {
        // An edge with no room for a single site means the offsets have eaten the die. Reporting
        // it is the difference between "no ring" and "a ring with a missing side".
        vyges_events::emit(
            &Event::new(
                "vyges-pad",
                Severity::Error,
                format!("row {} has no room for a single site", r.name),
            )
            .with_code("PAD-ROW-EMPTY")
            .with_objects(vec![format!("row:{}", r.name)]),
        );
    }
    let sites: i32 = rows.iter().map(|r| r.sites).sum();
    vyges_events::emit(
        &Event::new(
            "vyges-pad",
            if empty.is_empty() { Severity::Info } else { Severity::Error },
            format!("IO ring: {} row(s), {sites} site(s)", rows.len()),
        )
        .with_code("PAD-RING"),
    );
}

// On Linux the whole binary (Rust, C and C++) allocates through TCMalloc, as the reference does: naming
// the crate links it in place of `malloc` and `operator new`. See Cargo.toml for the pin.
// Not when this file is built into the library as `cli_main` (feature `suite`): the suite's binaries link
// it themselves.
#[cfg(all(feature = "tcmalloc", not(feature = "suite")))]
extern crate vyges_tcmalloc_lib;

pub fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    // ⛔ Before any database exists: libodb then logs to the events trail (stderr) only, and
    // stdout carries nothing but the report a caller parses.
    vyges_opendb::init_events_logging();
    match args.first().map(String::as_str) {
        // 🔑 **The commit, not just the version.** Two binaries can share a version and differ by a
        // fix, so a bug report needs the build. build.rs prefers GITHUB_SHA on CI, which is what stops
        // a release being stamped -dirty by the untracked files a release run leaves behind.
        //
        // ⚠️ Answered before --describe, --help and any argument parsing: asking a binary what it is
        // must not depend on the rest of the command line being valid.
        Some("--version") | Some("-V") => {
            println!("vyges-pad {} ({})", vyges_pad::VERSION, env!("VYGES_GIT_SHA"));
            println!("{}", vyges_pad::COPYRIGHT);
            ExitCode::SUCCESS
        }
        Some("--describe") => {
            println!("{}", describe());
            ExitCode::SUCCESS
        }
        Some("--help") | Some("-h") | None => {
            println!("{USAGE}");
            ExitCode::SUCCESS
        }
        Some("make-fake-io-site") => make_fake_io_site(&args[1..]),
        Some("make-io-sites") => make_io_sites(&args[1..]),
        Some("place-corners") => place_corners(&args[1..]),
        Some("place-pad") => place_pad(&args[1..]),
        Some("place-pads") => place_pads(&args[1..]),
        Some("connect-by-abutment") => connect_ring(&args[1..]),
        Some("place-bondpad") => place_bondpad(&args[1..]),
        Some("place-io-fill") => place_io_fill(&args[1..]),
        Some("place-io-terminals") => place_io_terminals(&args[1..]),
        Some("assign-io-bump") => assign_io_bump(&args[1..]),
        Some("rdl-route") => rdl_route(&args[1..]),
        Some("make-io-bump-array") => make_io_bump_array(&args[1..]),
        Some("remove-io-bump") => remove_io_bump(&args[1..], false),
        Some("remove-io-bump-array") => remove_io_bump(&args[1..], true),
        Some(other) => {
            diag!("vyges-pad: unknown command `{other}`\n\n{USAGE}");
            ExitCode::from(2)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_three_sites_and_the_offset_are_all_required() {
        assert!(parse_opts(&[]).is_err(), "a .odb is required");
        let o = parse_opts(&["d.odb".to_string()]).unwrap();
        for k in ["horizontal-site", "vertical-site", "corner-site", "offset"] {
            assert!(o.need(k).is_err(), "{k} should be required");
        }
        let dangling = ["d.odb", "--offset"].map(String::from);
        assert!(parse_opts(&dangling).unwrap_err().contains("--offset"));
        assert!(parse_opts(&["-x".to_string()]).unwrap_err().contains("unknown"));
    }

    #[test]
    fn a_rotation_defaults_to_none_and_a_bad_one_is_refused() {
        let o = parse_opts(&["d.odb".to_string()]).unwrap();
        assert_eq!(rotation(&o, "rotation-corner").unwrap(), Orient::R0);
        let set = parse_opts(&["d.odb", "--rotation-vertical", "MXR90"].map(String::from)).unwrap();
        assert_eq!(rotation(&set, "rotation-vertical").unwrap(), Orient::MXR90);
        let bad = parse_opts(&["d.odb", "--rotation-vertical", "sideways"].map(String::from)).unwrap();
        assert!(rotation(&bad, "rotation-vertical").is_err());
    }

    #[test]
    fn the_report_states_refused_when_an_edge_holds_no_sites() {
        // An offset that eats the die must not read as a successful empty ring.
        let row = |sites| Row {
            name: "IO_NORTH".into(),
            site: "S".into(),
            x: 0,
            y: 0,
            orient: Orient::R0,
            dir: RowDir::Horizontal,
            sites,
            pitch: 10,
        };
        let ok = [row(5)];
        assert!(report_json(&ok, &[], 1000).contains("\"status\": \"ok\""));
        let bad = [row(0)];
        let empty: Vec<&Row> = bad.iter().collect();
        assert!(report_json(&bad, &empty, 1000).contains("\"status\": \"refused\""));
    }

    #[test]
    fn an_option_this_engine_does_not_implement_is_refused_not_ignored() {
        // ⛔ `parse_opts` stores ANY `--option value`, so an unimplemented one used to be accepted
        // and never read: `rdl_route --pad-via via9_0` returned a route with no via and exit 0.
        let unimpl = [("pad-via", "an access via at each pad terminal")];
        let given = parse_opts(&["d.odb", "--pad-via", "via9_0"].map(String::from)).unwrap();
        assert!(
            refuse_unimplemented(&given, &unimpl).is_some(),
            "an unimplemented option must be refused, not stored and ignored"
        );
        // ⚠️ And it must refuse only what it names — otherwise every command loses its options.
        let clean = parse_opts(&["d.odb", "--layer", "metal10"].map(String::from)).unwrap();
        assert!(refuse_unimplemented(&clean, &unimpl).is_none());
    }

    #[test]
    fn the_descriptor_is_valid_json_and_states_what_is_out_of_scope() {
        let d: serde_json::Value = serde_json::from_str(DESCRIBE).expect("valid JSON");
        assert_eq!(d["name"], "pad");
        let limits = d["provenance_limitations"].as_array().expect("an array");
        // ⚠️ This assertion used to demand the descriptor call the RDL router OUT OF SCOPE, and it
        // kept passing long after `rdl-route` shipped -- a test pinning a claim that had stopped
        // being true, which is worse than no test: it actively defended the stale text against
        // correction. It now demands the opposite, and demands the WORD the current text uses.
        assert!(
            limits
                .iter()
                .any(|l| l.as_str().unwrap_or("").contains("RDL ROUTING is implemented here")),
            "the descriptor must state that RDL routing is implemented, not deferred elsewhere"
        );
        // Nothing may claim a command is unimplemented while `main` dispatches it. The SCOPE line
        // said five of them were, for a release.
        for verb in [
            "rdl-route",
            "place-bondpad",
            "connect-by-abutment",
            "make-io-bump-array",
            "place-io-terminals",
        ] {
            assert!(
                USAGE.contains(verb),
                "{verb} is dispatched but absent from USAGE"
            );
            assert!(
                !limits.iter().any(|l| {
                    let t = l.as_str().unwrap_or("");
                    t.contains(verb) && t.contains("are not implemented")
                }),
                "the descriptor calls {verb} unimplemented, but main dispatches it"
            );
        }
        assert!(
            limits.iter().any(|l| l.as_str().unwrap_or("").contains("MEASURED")),
            "the descriptor must state what was measured"
        );
    }
}

#[cfg(test)]
mod pin_tests {
    use super::{describe, PIN_TOKEN};

    #[test]
    fn the_descriptor_names_what_this_engine_does_NOT_have() {
        // ⛔ The SCOPE line lists what exists and is silent about what does not — which is how it
        // came to be true and useless at the same time. This pins the other side: every command
        // and option upstream has that we do not must be named, or this fails.
        let d: serde_json::Value = serde_json::from_str(&describe()).expect("valid JSON");
        let limits: Vec<String> = d["provenance_limitations"]
            .as_array()
            .expect("an array")
            .iter()
            .map(|v| v.as_str().unwrap_or_default().to_string())
            .collect();
        let absence = limits
            .iter()
            .find(|t| t.starts_with("ABSENCE"))
            .expect("the descriptor must carry an ABSENCE limitation, not only a SCOPE one");
        // ⛔ `make_fake_io_site` came OFF this list when it shipped. A descriptor that keeps
        // claiming an absence after the gap is closed is the same defect as one that claims a
        // presence before it exists -- this engine has had both, and a test pinned the stale
        // claim last time.
        for missing in ["remove_io_rows", "--bump-via", "--pad-via", "--dont-route"] {
            assert!(
                absence.contains(missing),
                "the descriptor does not say that {missing} is missing or unhonoured"
            );
        }
        assert!(
            super::USAGE.contains("make-fake-io-site"),
            "make-fake-io-site is claimed as implemented but is not in --help"
        );
    }

    #[test]
    fn the_descriptor_reports_the_pin_this_binary_was_built_against() {
        let d = describe();
        assert!(
            !d.contains(PIN_TOKEN),
            "the pin placeholder survived into the output -- the substitution did not run"
        );
        let v: serde_json::Value =
            serde_json::from_str(&d).expect("the descriptor is still valid JSON once filled in");
        assert_eq!(
            v["openroad_pin"], super::CRATE_PIN,
            "the descriptor must report the pin this binary was actually built against"
        );
        assert_eq!(super::CRATE_PIN.len(), 40, "a full commit SHA, not an abbreviation");
    }

    /// ⛔ The whole point of inheriting the pin is that no engine carries one of its own.
    #[test]
    fn no_sha_is_hardcoded_anywhere_in_the_descriptor() {
        let raw = super::DESCRIBE;
        for tok in raw.split(|c: char| !c.is_ascii_hexdigit()) {
            assert!(
                tok.len() < 40,
                "{tok} looks like a hardcoded commit -- use the {PIN_TOKEN} placeholder"
            );
        }
    }
}

#[cfg(test)]
mod maturity_guard {
    //! ⛔ **`maturity` is a CLOSED ENUM of three** — `discovered`, `structured`,
    //! `workflow-validated` — and an unrecognised word is not a modest claim, it is a DISCARDED
    //! RESULT. `Maturity::parse` returns `None`, the consumer treats the engine as `discovered`,
    //! `can_assert()` is false, and the verdict is suppressed to `unknown` however well-formed
    //! the assertion is. The JSON schema's `enum` rejects it too.
    //!
    //! ⚠️ **Four engines shipped an invalid one at once** — `ppl`, `pad` and `dpl` said `partial`,
    //! `pdn` said `correlated` — each chosen to sound honest about incompleteness, each silently
    //! throwing its own verdict away. None of the four had a test on it.
    //!
    //! 🔑 **The rung is about the shape of the EVIDENCE, not feature completeness.** What is
    //! unbuilt belongs in `provenance_limitations`, which is required and can carry nuance a
    //! one-word rung cannot. `workflow-validated` additionally needs a pinned design IN THIS
    //! REPO that the suite runs end to end and asserts against.
    use super::DESCRIBE;

    #[test]
    fn maturity_is_one_of_the_three_legal_rungs() {
        let v: serde_json::Value =
            serde_json::from_str(DESCRIBE).expect("the descriptor is valid JSON");
        let m = v["maturity"].as_str().unwrap_or_default().to_string();
        assert!(["discovered", "structured", "workflow-validated"].contains(&m.as_str()),
                "`{m}` is not a legal maturity; an unrecognised one suppresses the verdict");
        assert!(!v["provenance_limitations"].as_array().expect("required").is_empty(),
                "provenance_limitations is required and states what the hash does not cover");
    }
}

#[cfg(test)]
mod descriptor_args_tests {
    use super::DESCRIBE;
    /// Every advertised input reaches the command line, and every command-line token is
    /// advertised -- for the main operation and each `tools[]` entry. `vyges mcp` builds the
    /// argv from these and refuses an argument the template would drop; 0.1.51 shipped inputs
    /// that never arrived (ifp's die area, ppl's layers, fin's rules).
    #[test]
    fn every_advertised_input_reaches_the_command_line() {
        use std::collections::BTreeSet;
        let d: serde_json::Value = serde_json::from_str(DESCRIBE).expect("descriptor is valid JSON");
        let mut ops = vec![d.clone()];
        ops.extend(d["tools"].as_array().cloned().unwrap_or_default());
        for op in &ops {
            let inv = &op["invocation"];
            let mut used: BTreeSet<String> = inv["args_template"]
                .as_array()
                .expect("an args_template")
                .iter()
                .filter_map(|t| t.as_str())
                .filter(|t| t.starts_with('{') && t.ends_with('}'))
                .map(|t| t[1..t.len() - 1].to_string())
                .collect();
            if let Some(o) = inv.get("optional") {
                let o = o.as_array().expect("invocation.optional is an array of {arg, flag}");
                used.extend(o.iter().map(|x| x["arg"].as_str().expect("an arg").to_string()));
            }
            let props: BTreeSet<String> = op["inputs"]["properties"]
                .as_object()
                .expect("inputs.properties")
                .keys()
                .cloned()
                .collect();
            assert_eq!(used, props, "{}: command line vs advertised inputs", op["name"]);
        }
    }
}

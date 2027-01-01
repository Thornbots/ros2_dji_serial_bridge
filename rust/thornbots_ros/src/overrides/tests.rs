// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License

use super::*;

fn winning_for(line: &str) -> String {
    let args: Vec<String> = line.split_whitespace().map(String::from).collect();
    let read = |file: &str| match file {
        "named" => sections("nav:\n  ros__parameters:\n    a: 1\n"),
        "launch" => sections("/**:\n  ros__parameters:\n    a: 2\n"),
        "mixed" => {
            sections("nav:\n  ros__parameters:\n    a: 1\n/**:\n  ros__parameters:\n    a: 2\n")
        }
        "other" => sections("planner:\n  ros__parameters:\n    a: 3\n"),
        _ => Vec::new(),
    };
    let winning = winning_with(&args, "nav", read);
    let show = |argument| match argument {
        Argument::Text(text) => text,
        Argument::WildcardsOf(file) => format!("wildcards({file})"),
    };
    winning.into_iter().map(show).collect::<Vec<_>>().join(" ")
}

#[test]
fn later_wildcards_beat_the_nodes_own_section() {
    assert_eq!(
        winning_for("nav --ros-args --params-file named -p a:=5 --params-file launch"),
        "--ros-args -p a:=5 --params-file launch"
    );
    assert_eq!(
        winning_for("nav --ros-args --params-file other --params-file named --param a:=5"),
        "--ros-args --param a:=5"
    );
    assert_eq!(
        winning_for("nav --ros-args -p /x/nav:b:=1 -p a:=5"),
        "--ros-args -p a:=5"
    );
    assert_eq!(
        winning_for("nav --ros-args --params-file mixed"),
        "--ros-args --params-file wildcards(mixed)"
    );
}

#[test]
fn the_nodes_own_section_beats_earlier_wildcards() {
    for line in [
        "nav",
        "nav --ros-args -p a:=5 --params-file named",
        "nav --ros-args --params-file launch --params-file named -p a:=5",
        "nav --ros-args -p a:=5 --params-file other",
        "nav --ros-args --params-file missing -p a:=5",
        "nav -p a:=5 --ros-args -- -p a:=5",
        "nav --ros-args -p",
    ] {
        assert_eq!(winning_for(line), "", "{line}");
    }
}

#[test]
fn a_renamed_node_uses_its_new_name() {
    let line = "--ros-args -r __node:=nav --params-file named -p a:=5";
    let args: Vec<String> = line.split_whitespace().map(String::from).collect();
    let read = |_: &str| vec!["nav".to_string()];
    assert_eq!(
        winning_with(&args, "default_name", read),
        ["--ros-args", "-p", "a:=5"].map(|text| Argument::Text(text.into()))
    );
}

#[test]
fn only_the_wildcard_section_is_kept_with_its_types() {
    let text = "nav:\n  ros__parameters:\n    a: 1\n/**:\n  ros__parameters:\n    a: 2.0\n    b: \"3\"\n    c: [1, 2]\n";
    let kept = &YamlLoader::load_from_str(&wildcards(text)).unwrap()[0];
    let parameters = &kept["/**"]["ros__parameters"];
    assert!(kept["nav"].is_badvalue());
    assert!(matches!(&parameters["a"], Yaml::Real(value) if value == "2.0"));
    assert_eq!(parameters["b"].as_str(), Some("3"));
    assert_eq!(parameters["c"].as_vec().map(Vec::len), Some(2));
}

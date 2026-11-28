//! The behaviours of the host application for the differential driver (task T.5): the same model with other answers
//! of the host.
//!
//! A scenario gives the answers of the host through its profile, the callbacks that it registers, and the answers of
//! each node (`answers`). A [`Host`] changes one of them for the whole model: the answer of `circle_allow_zero_radius`
//! or of `circle_allow_inversion` for each circle, or the registration of the query callbacks of [`QUERY_CALLBACKS`].
//! The change is a plain change of the scenario. Thus the example file of a host behaviour plays as each other
//! scenario, and the scenarios of the repository keep their behaviour.
//!
//! The maths frustum (`DCM_register_maths_frustum_functions`) is not a behaviour of this module. The runners do not
//! register it, and the port does not implement the function.

use serde::{Deserialize, Serialize};

use crate::frustum::QUERY_CALLBACKS;
use crate::scenario::{EnumValue, Profile, Scenario, Shape};

/// One behaviour of the host application.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Host {
    /// The answers of the profile of the scenario
    #[default]
    Base,
    /// `circle_allow_zero_radius` gives `DCM_ALLOW_ZERO_RADIUS_ON` for each circle
    ZeroRadiusOn,
    /// `circle_allow_zero_radius` gives `DCM_ALLOW_ZERO_RADIUS_OFF` for each circle, as COMSOL does
    ZeroRadiusOff,
    /// `circle_allow_zero_radius` gives `DCM_ALLOW_ZERO_RADIUS_DEFAULT` for each circle
    ZeroRadiusDefault,
    /// `circle_allow_inversion` gives `DCM_ALLOW_CIRCLE_INVERSION_ON` for each circle
    InversionOn,
    /// `circle_allow_inversion` gives `DCM_ALLOW_CIRCLE_INVERSION_OFF` for each circle
    InversionOff,
    /// `circle_allow_inversion` gives `DCM_ALLOW_CIRCLE_INVERSION_OFF_STRICT` for each circle
    InversionOffStrict,
    /// `circle_allow_inversion` gives `DCM_ALLOW_CIRCLE_INVERSION_DEFAULT` for each circle
    InversionDefault,
    /// The application registers the query callbacks of [`QUERY_CALLBACKS`], which give the answers of the scenario
    Queries,
}

impl Host {
    /// The behaviours, in the sequence of their declaration.
    pub const ALL: [Self; 9] = [
        Self::Base,
        Self::ZeroRadiusOn,
        Self::ZeroRadiusOff,
        Self::ZeroRadiusDefault,
        Self::InversionOn,
        Self::InversionOff,
        Self::InversionOffStrict,
        Self::InversionDefault,
        Self::Queries,
    ];

    /// Return the name of the behaviour, as the JSON and the driver give it.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Base => "base",
            Self::ZeroRadiusOn => "zero_radius_on",
            Self::ZeroRadiusOff => "zero_radius_off",
            Self::ZeroRadiusDefault => "zero_radius_default",
            Self::InversionOn => "inversion_on",
            Self::InversionOff => "inversion_off",
            Self::InversionOffStrict => "inversion_off_strict",
            Self::InversionDefault => "inversion_default",
            Self::Queries => "queries",
        }
    }

    /// Return the behaviour of a name, or `None` for a name that is not known.
    #[must_use]
    pub fn parse(text: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|host| host.name() == text)
    }

    /// Return the query callback and the answer that the behaviour gives for each circle, or `None` for a behaviour
    /// with no answer.
    const fn answer(self) -> Option<(&'static str, &'static str)> {
        let zero = "circle_allow_zero_radius";
        let inversion = "circle_allow_inversion";
        Some(match self {
            Self::Base | Self::Queries => return None,
            Self::ZeroRadiusOn => (zero, "DCM_ALLOW_ZERO_RADIUS_ON"),
            Self::ZeroRadiusOff => (zero, "DCM_ALLOW_ZERO_RADIUS_OFF"),
            Self::ZeroRadiusDefault => (zero, "DCM_ALLOW_ZERO_RADIUS_DEFAULT"),
            Self::InversionOn => (inversion, "DCM_ALLOW_CIRCLE_INVERSION_ON"),
            Self::InversionOff => (inversion, "DCM_ALLOW_CIRCLE_INVERSION_OFF"),
            Self::InversionOffStrict => (inversion, "DCM_ALLOW_CIRCLE_INVERSION_OFF_STRICT"),
            Self::InversionDefault => (inversion, "DCM_ALLOW_CIRCLE_INVERSION_DEFAULT"),
        })
    }

    /// Return `true` if the behaviour changes a scenario of the profile `profile`. A profile of COMSOL registers each
    /// query callback, answers `DCM_ALLOW_ZERO_RADIUS_OFF`, and gives the default of the library for the inversion.
    /// Thus three behaviours are the base behaviour of COMSOL.
    #[must_use]
    pub const fn applies_to(self, profile: Profile) -> bool {
        match self {
            Self::ZeroRadiusOff | Self::InversionDefault | Self::Queries => !profile.is_comsol(),
            _ => true,
        }
    }

    /// Return the scenario with the behaviour: the base scenario, or a variant whose name gets `_` and the name of the
    /// behaviour. A variant registers the callbacks of the behaviour, and each circle gets the answer of the
    /// behaviour. O(n·m) in the nodes and the callbacks.
    #[must_use]
    pub fn apply(self, scenario: &Scenario) -> Scenario {
        if self == Self::Base {
            return scenario.clone();
        }
        let suffix = format!("_{}", self.name());
        let Some((callback, answer)) = self.answer() else {
            return scenario.with_callbacks(&suffix, &QUERY_CALLBACKS);
        };
        let mut variant = scenario.with_callbacks(&suffix, &[callback]);
        for spec in &mut variant.geometry {
            if matches!(spec.shape, Shape::Circle { .. }) {
                spec.answers
                    .insert(callback.to_owned(), EnumValue::Name(answer.to_owned()));
            }
        }
        variant
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::generate::{GeneratorProfile, generate_with};

    /// Return a model of a profile with a circle.
    fn with_circle(profile: GeneratorProfile) -> Scenario {
        (0..)
            .map(|seed| generate_with(profile, seed, 30))
            .find(|s| s.geometry.iter().any(|g| matches!(g.shape, Shape::Circle { .. })))
            .unwrap_or_else(|| generate_with(profile, 0, 30))
    }

    #[test]
    fn each_name_gives_its_behaviour() {
        for host in Host::ALL {
            assert_eq!(Host::parse(host.name()), Some(host));
            let text = serde_json::to_string(&host).unwrap();
            assert_eq!(text, format!("\"{}\"", host.name()));
        }
        assert_eq!(Host::parse("maths"), None);
        assert_eq!(Host::default(), Host::Base);
    }

    #[test]
    fn a_behaviour_answers_for_each_circle_and_registers_its_callback() {
        let comsol = with_circle(GeneratorProfile::Comsol);
        assert_eq!(Host::Base.apply(&comsol), comsol);
        let on = Host::ZeroRadiusOn.apply(&comsol);
        assert_eq!(on.name, format!("{}_zero_radius_on", comsol.name));
        assert_eq!(on.callbacks, comsol.callbacks, "COMSOL registers the callback");
        let circles = on.geometry.iter().filter(|g| matches!(g.shape, Shape::Circle { .. }));
        for spec in circles {
            assert_eq!(
                spec.answers["circle_allow_zero_radius"],
                EnumValue::Name("DCM_ALLOW_ZERO_RADIUS_ON".to_owned())
            );
        }
        assert!(
            on.geometry
                .iter()
                .filter(|g| !matches!(g.shape, Shape::Circle { .. }))
                .all(|g| g.answers.is_empty())
        );
        let cad = with_circle(GeneratorProfile::Cad);
        let strict = Host::InversionOffStrict.apply(&cad);
        assert!(strict.registers("circle_allow_inversion") && !cad.registers("circle_allow_inversion"));
        let queries = Host::Queries.apply(&cad);
        assert!(QUERY_CALLBACKS.iter().all(|name| queries.registers(name)));
        assert_eq!(queries.callbacks.len(), cad.callbacks.len() + QUERY_CALLBACKS.len());
    }

    #[test]
    fn three_behaviours_are_the_base_of_comsol() {
        let applies: Vec<Host> = Host::ALL
            .into_iter()
            .filter(|host| host.applies_to(Profile::ComsolBatch))
            .collect();
        assert_eq!(applies.len(), 6);
        assert!(!applies.contains(&Host::ZeroRadiusOff) && !applies.contains(&Host::Queries));
        assert!(Host::ALL.iter().all(|host| host.applies_to(Profile::Oracle)));
    }
}

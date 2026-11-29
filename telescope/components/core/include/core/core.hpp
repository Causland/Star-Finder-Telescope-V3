/// @file
/// Common definitions for the portable application core.

#pragma once

// Both builds compile as C++26 (gnu++26). C++23 reports 202302L; C++26 reports a later value.
static_assert(__cplusplus > 202302L, "The telescope core is written against C++26");

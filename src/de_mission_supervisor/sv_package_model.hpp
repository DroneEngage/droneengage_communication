#ifndef SV_PACKAGE_MODEL_H_
#define SV_PACKAGE_MODEL_H_

#include "sv_types.hpp"

namespace de
{
namespace mission_supervisor
{

/**
 * @brief MP-0510: every de.package/N schema literal this build accepts,
 * in ascending order. Published verbatim in the 1089 capability report
 * (comm state pkg_schemas) so the GCS can check a role's compiled
 * schema before PREPARE. svPackageFromJson validates against this list
 * so the parser and the report cannot drift. Header-only so the
 * capability registry (and its standalone test binary) can read it
 * without linking the package model.
 */
inline const std::vector<std::string> SV_ACCEPTED_PACKAGE_SCHEMAS =
{
    "de.package/2",
    "de.package/2.1",
    "de.package/2.2",
    "de.package/2.3",
    "de.package/2.4",
    "de.package/2.5",
    "de.package/2.6",
    "de.package/2.7"
};

/**
 * @brief parse a de.package/2 JSON document into the package model.
 * @throws std::invalid_argument with a path-like message on a bad shape.
 */
SvPackage svPackageFromJson (const Json_de& j);

}
}

#endif

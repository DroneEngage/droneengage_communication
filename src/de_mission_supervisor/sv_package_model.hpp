#ifndef SV_PACKAGE_MODEL_H_
#define SV_PACKAGE_MODEL_H_

#include "sv_types.hpp"

namespace de
{
namespace mission_supervisor
{

/**
 * @brief parse a de.package/2 JSON document into the package model.
 * @throws std::invalid_argument with a path-like message on a bad shape.
 */
SvPackage svPackageFromJson (const Json_de& j);

}
}

#endif

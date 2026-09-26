// MissionFile.h

#ifndef MISSION_FILE_H_
#define MISSION_FILE_H_

#include <string>

namespace de {
namespace mission {

class CMissionFile {
public:
    static CMissionFile& getInstance() {
        static CMissionFile instance;
        return instance;
    }

    CMissionFile(CMissionFile const&) = delete;
    void operator=(CMissionFile const&) = delete;

protected:
    CMissionFile() {}

public:
    ~CMissionFile() {}

public:
    std::string readMissionFile(const std::string& file_name);
    void writeMissionFile(const std::string& file_name, const std::string& file_content);
    void deleteMissionFile(const std::string& file_name);

public:
    // path of the persisted plan file ("de_plan_file" config key, default "de_plan.json")
    void setMissionFilePath(const std::string& file_path) { m_mission_file_path = file_path; }
    const std::string& getMissionFilePath() const { return m_mission_file_path; }

private:
    std::string m_mission_file_path = "de_plan.json";
};

} // namespace mission
} // namespace de

#endif // MISSION_FILE_H_
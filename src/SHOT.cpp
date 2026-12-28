/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "Environment.h"
#include "Output.h"
#include "Report.h"
#include "Settings.h"
#include "Solver.h"
#include "Utilities.h"

#include "Debug/PointEvaluation.h"
#include "Debug/RunRecord.h"

#include "argh.h"

#ifdef HAS_STD_FILESYSTEM
#include <filesystem>
namespace fs = std;
#endif

#ifdef HAS_STD_EXPERIMENTAL_FILESYSTEM
#include <experimental/filesystem>
namespace fs = std::experimental;
#endif

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <string>

using namespace SHOT;

// The exit codes of the executable, which give the outcome of the run and not the model status (e.g. infeasibility),
// since this is given in the result files
enum class E_ExitCode : int
{
    Success = 0,
    UsageError = 1, // Invalid command line, e.g. no problem file given
    InputError = 2, // The problem or options file cannot be found or read
    SolverError = 3, // The problem could not be solved because of an error
    OutputError = 4 // A result or options file could not be written
};

int main(int argc, char* argv[])
{
    Solver solver;
    auto env = solver.getEnvironment();
    bool useASL = false;
    bool headerPrinted = false;
    VectorString rejectedOptions;

    argh::parser cmdl;
    cmdl.add_params({ "--opt", "--osol" });
    cmdl.add_params({ "--osrl", "--trc", "--log" });
    cmdl.add_params({ "--sol" });
    cmdl.add_params({ "--docs" });
    cmdl.add_params({ "--debug", "--evaluate-point" });

    cmdl.parse(argc, argv);

    if(cmdl[{ "--version", "-v" }])
    {
        std::cout << "SHOT " << Solver::getVersion() << std::endl;
        return static_cast<int>(E_ExitCode::Success);
    }

    std::string filename;
    fs::filesystem::path resultFile, optionsFile, traceFile, logFile, solFile, gdxFile;

    // Read or create the file for the log
    if(cmdl("--log")) // Have specified a log-file
    {
        filename = cmdl("--log").str();
        logFile = fs::filesystem::current_path() / fs::filesystem::path(filename);
        solver.setLogFile(logFile.string());
    }
    else
    {
        logFile = fs::filesystem::current_path() / fs::filesystem::path("SHOT.log");
        solver.setLogFile(logFile.string());
    }

    if(cmdl["--help"])
    {
        solver.outputSolverHeader();
        headerPrinted = true;

#ifdef SIMPLE_OUTPUT_CHARS
        env->output->outputInfo("-----------------------------------------------------------------------------------"
                                "-----------------------------------");
#else
        env->output->outputInfo("╶──────────────────────────────────────────────────────────────────────────────────"
                                "───────────────────────────────────╴");
#endif

        env->output->outputInfo("");

        env->output->outputCritical(" Usage: SHOT PROBLEMFILE [ARGUMENTS] [OPTIONS]");
        env->output->outputCritical("");
        env->output->outputCritical(" SHOT has been compiled with support for the following problem formats ");

#ifdef HAS_AMPL
        env->output->outputCritical("   AMPL (.nl) ");
#endif
#ifdef HAS_GAMS
        env->output->outputCritical("   GAMS (.gms) ");
#endif
        env->output->outputCritical("   OSiL (.osil or .xml) ");
        env->output->outputCritical("");
        env->output->outputCritical("  The following command line arguments can also be used:");
        env->output->outputCritical("");
#ifdef HAS_AMPL
        env->output->outputCritical("   --AMPL                   Activates ASL support. Only to be used with nl-files");
#endif
        env->output->outputCritical("   --debug [DIRECTORY]      Saves debug information in the specified directory");
        env->output->outputCritical("                            If DIRECTORY is empty a temporary directory is used");
        env->output->outputCritical("   --log FILE               Sets the filename for the log file");
        env->output->outputCritical("   --opt [FILE]             Reads in options from FILE in GAMS format");
        env->output->outputCritical(
            "                            If FILE is empty, a new options file SHOT.opt will be created");
        env->output->outputCritical("   --osol [FILE]            Reads in options from FILE in OSoL format");
        env->output->outputCritical(
            "                            If FILE is empty, a new options file SHOT.osol will be created");
        env->output->outputCritical("   --osrl FILE              Sets the filename for the OSrL result file");
        env->output->outputCritical(
            "   --trc [FILE]             Prints a trace file to <problemname>.trc or specified filename");
        env->output->outputCritical("   --evaluate-point FILE    Evaluates a point and stops after reformulation");
        env->output->outputCritical("   --version, -v            Prints the version of SHOT");
        env->output->outputCritical("");
        env->output->outputCritical("");
        env->output->outputCritical("  It is possible to specify options directly using the the command line:");
        env->output->outputCritical("");
        env->output->outputCritical("   OPTIONNAME=VALUE OPTIONNAME=VALUE ...");
        env->output->outputCritical("");
        env->output->outputCritical("  See the documentation for valid options. For example:");
        env->output->outputCritical("");
        env->output->outputCritical("   Termination.TimeLimit=100.0   Sets the time limit to 100 seconds");
        env->output->outputCritical("");
        env->output->outputCritical("  Can also use the following shorthand options:");
        env->output->outputCritical("");
        env->output->outputCritical("   --convex                 Assumes the problem is convex");
#ifdef HAS_CBC
        env->output->outputCritical("   --mip=cbc                Sets the MIP solver to Cbc");
#endif
#ifdef HAS_HIGHS
        env->output->outputCritical("   --mip=highs              Sets the MIP solver to HiGHS");
#endif
#ifdef HAS_CPLEX
        env->output->outputCritical("   --mip=cplex              Sets the MIP solver to Cplex");
#endif
#ifdef HAS_GUROBI
        env->output->outputCritical("   --mip=gurobi             Sets the MIP solver to Gurobi");
#endif
#ifdef HAS_SCIP
        env->output->outputCritical("   --mip=scip               Sets the MIP solver to SCIP");
#endif
#ifdef HAS_CONOPT
        env->output->outputCritical("   --nlp=conopt             Sets the primal NLP solver to CONOPT");
#endif
#ifdef HAS_IPOPT
        env->output->outputCritical("   --nlp=ipopt              Sets the primal NLP solver to Ipopt");
#endif

#ifdef HAS_GAMS
        env->output->outputCritical("   --nlp=gams               Use primal NLP solver from GAMS");
#endif

#ifdef HAS_UNO
        env->output->outputCritical("   --nlp=uno                Sets the primal NLP solver to Uno");
#endif

        env->output->outputCritical("   --nlp=shot               Use SHOT as primal NLP solver");

#ifdef HAS_CPLEX
        env->output->outputCritical("   --tree={single, multi}   Activates single- or multi-tree strategy");
#elif HAS_GUROBI

        env->output->outputCritical("   --tree={single, multi}   Activates single- or multi-tree strategy");
#endif
        env->output->outputCritical("   --threads=VALUE          Sets the maximum number of threads to use");
        env->output->outputCritical("   --absgap=VALUE           Sets the absolute objective gap tolerance");
        env->output->outputCritical("   --relgap=VALUE           Sets the relative objective gap tolerance");
        env->output->outputCritical("   --timelimit=VALUE        Sets the time-limit in seconds");
        env->output->outputCritical("");

        return static_cast<int>(E_ExitCode::Success);
    }

    // Generate a markup file with the options
    if(cmdl["--docs"])
    {
        if(!headerPrinted)
        {
            solver.outputSolverHeader();
            headerPrinted = true;
        }

#ifdef SIMPLE_OUTPUT_CHARS
        env->output->outputInfo("-----------------------------------------------------------------------------------"
                                "-----------------------------------");
#else
        env->output->outputInfo("╶──────────────────────────────────────────────────────────────────────────────────"
                                "───────────────────────────────────╴");
#endif

        env->output->outputInfo("");

        std::string markup = solver.getSettingsAsMarkup();

        auto filepath = fs::filesystem::current_path() / fs::filesystem::path("options.md");
        if(!Utilities::writeStringToFile(filepath.string(), markup))
        {
            env->output->outputCritical(" Error when writing markup file: " + filepath.string());
            return static_cast<int>(E_ExitCode::OutputError);
        }
        else
            env->output->outputInfo(fmt::format(" Default options documentation written to: {}", filepath.string()));

        env->output->outputInfo("");
    }

    // Read or create options file

    bool defaultOptionsGenerated = false;

    if(cmdl("--opt")) // Have specified a opt-file
    {
        filename = cmdl("--opt").str();
        auto filepath = fs::filesystem::current_path() / fs::filesystem::path(filename);

        if(fs::filesystem::exists(filepath))
        {
            optionsFile = filepath;
        }
        else
        {
            if(!headerPrinted)
            {
                solver.outputSolverHeader();
                headerPrinted = true;
            }

#ifdef SIMPLE_OUTPUT_CHARS
            env->output->outputInfo(
                "-----------------------------------------------------------------------------------"
                "-----------------------------------");
#else
            env->output->outputInfo(
                "╶──────────────────────────────────────────────────────────────────────────────────"
                "───────────────────────────────────╴");
#endif

            env->output->outputInfo("");

            env->output->outputCritical(" Options file not found: " + filepath.string());
            return static_cast<int>(E_ExitCode::InputError);
        }
    }
    else if(cmdl["--opt"]) // Create a new opt-file  or read from default file (SHOT.opt)
    {
        auto filepath = fs::filesystem::current_path() / fs::filesystem::path("SHOT.opt");

        if(fs::filesystem::exists(filepath))
        {
            optionsFile = filepath;
        }
        else
        {
            // Create option file
            if(!Utilities::writeStringToFile(filepath.string(), solver.getOptions()))
            {
                if(!headerPrinted)
                {
                    solver.outputSolverHeader();
                    headerPrinted = true;
                }

#ifdef SIMPLE_OUTPUT_CHARS
                env->output->outputInfo(
                    "-----------------------------------------------------------------------------------"
                    "-----------------------------------");
#else
                env->output->outputInfo(
                    "╶──────────────────────────────────────────────────────────────────────────────────"
                    "───────────────────────────────────╴");
#endif

                env->output->outputInfo("");

                env->output->outputCritical(" Error when writing options file: " + filepath.string());
                return static_cast<int>(E_ExitCode::OutputError);
            }

            defaultOptionsGenerated = true;
            optionsFile = filepath;
        }
    }
    else if(cmdl("--osol")) // Have specified a OSoL-file
    {
        filename = cmdl("--osol").str();
        auto filepath = fs::filesystem::current_path() / fs::filesystem::path(filename);

        if(fs::filesystem::exists(filepath))
        {
            optionsFile = filepath;
        }
        else
        {
            if(!headerPrinted)
            {
                solver.outputSolverHeader();
                headerPrinted = true;
            }

#ifdef SIMPLE_OUTPUT_CHARS
            env->output->outputInfo(
                "-----------------------------------------------------------------------------------"
                "-----------------------------------");
#else
            env->output->outputInfo(
                "╶──────────────────────────────────────────────────────────────────────────────────"
                "───────────────────────────────────╴");
#endif

            env->output->outputInfo("");

            env->output->outputCritical(" Options file not found: " + filepath.string());
            return static_cast<int>(E_ExitCode::InputError);
        }
    }
    else if(cmdl["--osol"]) // Create a new OSoL-file  or read from default file (SHOT.osol)
    {
        auto filepath = fs::filesystem::current_path() / fs::filesystem::path("SHOT.osol");

        if(fs::filesystem::exists(filepath))
        {
            optionsFile = filepath;
        }
        else
        {
            // Create option file
            if(!Utilities::writeStringToFile(filepath.string(), solver.getOptionsOSoL()))
            {
                if(!headerPrinted)
                {
                    solver.outputSolverHeader();
                    headerPrinted = true;
                }

#ifdef SIMPLE_OUTPUT_CHARS
                env->output->outputInfo(
                    "-----------------------------------------------------------------------------------"
                    "-----------------------------------");
#else
                env->output->outputInfo(
                    "╶──────────────────────────────────────────────────────────────────────────────────"
                    "───────────────────────────────────╴");
#endif

                env->output->outputInfo("");

                env->output->outputCritical(" Error when writing options file: " + filepath.string());
                return static_cast<int>(E_ExitCode::OutputError);
            }

            defaultOptionsGenerated = true;
            optionsFile = filepath;
        }
    }

    if(!defaultOptionsGenerated)
    {
        if(!optionsFile.empty() && !solver.setOptionsFromFile(optionsFile.string()))
        {
            if(!headerPrinted)
            {
                solver.outputSolverHeader();
                headerPrinted = true;
            }

#ifdef SIMPLE_OUTPUT_CHARS
            env->output->outputInfo(
                "-----------------------------------------------------------------------------------"
                "-----------------------------------");
#else
            env->output->outputInfo(
                "╶──────────────────────────────────────────────────────────────────────────────────"
                "───────────────────────────────────╴");
#endif

            env->output->outputInfo("");

            env->output->outputCritical(" Cannot set options from file: " + optionsFile.string());
            return static_cast<int>(E_ExitCode::InputError);
        }
    }

// Reads options specified in the command line arguments
#if HAS_AMPL
    if(cmdl[{ "--AMPL", "-AMPL" }])
    {
        useASL = true;

        // We always want to write to where the problem is when called by ASL
        solver.updateSetting(
            "Output.OutputDirectory", static_cast<int>(ES_OutputDirectory::Problem), E_SettingPriority::UserAPI);
    }
#endif

    if(cmdl["--convex"])
        solver.updateSetting("Model.Convexity.AssumeConvex", true, E_SettingPriority::UserAPI);

    if(cmdl["--debug"])
        solver.updateSetting("Output.Debug.Enable", true, E_SettingPriority::UserAPI);

    std::string debugPath;
    if(cmdl("--debug"))
    {
        debugPath = cmdl("--debug").str();
        solver.updateSetting("Output.Debug.Enable", true, E_SettingPriority::UserAPI);
        solver.updateSetting("Output.Debug.Path", debugPath, E_SettingPriority::UserAPI);
    }

    std::string argValue;

    if(cmdl("--mip") >> argValue)
    {
#ifdef HAS_CBC
        if(argValue == "cbc")
            solver.updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Cbc), E_SettingPriority::UserAPI);
#endif
#ifdef HAS_HIGHS
        if(argValue == "highs")
            solver.updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Highs), E_SettingPriority::UserAPI);
#endif
#ifdef HAS_CPLEX
        if(argValue == "cplex")
            solver.updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Cplex), E_SettingPriority::UserAPI);
#endif
#ifdef HAS_GUROBI
        if(argValue == "gurobi")
            solver.updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Gurobi), E_SettingPriority::UserAPI);
#endif
#ifdef HAS_SCIP
        if(argValue == "scip")
            solver.updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::SCIP), E_SettingPriority::UserAPI);
#endif
    }

    if(cmdl("--nlp") >> argValue)
    {
#ifdef HAS_GAMS
        if(argValue == "gams")
            solver.updateSetting(
                "Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::GAMS), E_SettingPriority::UserAPI);
#endif
#ifdef HAS_IPOPT
        if(argValue == "ipopt")
            solver.updateSetting(
                "Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt), E_SettingPriority::UserAPI);
#endif
        if(argValue == "conopt")
            solver.updateSetting(
                "Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Conopt), E_SettingPriority::UserAPI);
#ifdef HAS_UNO
        if(argValue == "uno")
            solver.updateSetting(
                "Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Uno), E_SettingPriority::UserAPI);
#endif
        if(argValue == "shot")
            solver.updateSetting(
                "Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::SHOT), E_SettingPriority::UserAPI);
    }

    if(cmdl("--tree") >> argValue)
    {
#ifdef HAS_CPLEX
        if(argValue == "single")
            solver.updateSetting(
                "Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::SingleTree), E_SettingPriority::UserAPI);
        else if(argValue == "multi")
            solver.updateSetting(
                "Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree), E_SettingPriority::UserAPI);
#endif
#ifdef HAS_GUROBI
        if(argValue == "single")
            solver.updateSetting(
                "Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::SingleTree), E_SettingPriority::UserAPI);
        else if(argValue == "multi")
            solver.updateSetting(
                "Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree), E_SettingPriority::UserAPI);
#endif
    }

    if(cmdl("--threads") >> argValue)
    {
        try
        {
            solver.setNumberOfThreads(std::stoi(argValue));
        }
        catch(const std::exception&)
        {
            env->output->outputCritical(" Cannot read value for parameter 'threads'");
        }
    }

    if(cmdl("--absgap") >> argValue)
    {
        try
        {
            solver.updateSetting("Termination.ObjectiveGap.Absolute", std::stod(argValue), E_SettingPriority::UserAPI);
        }
        catch(const std::exception&)
        {
            env->output->outputCritical(" Cannot read value for parameter 'absgap'");
        }
    }

    if(cmdl("--relgap") >> argValue)
    {
        try
        {
            solver.updateSetting("Termination.ObjectiveGap.Relative", std::stod(argValue), E_SettingPriority::UserAPI);
        }
        catch(const std::exception&)
        {
            env->output->outputCritical(" Cannot read value for parameter 'relgap'");
        }
    }

    if(cmdl("--timelimit") >> argValue)
    {
        try
        {
            solver.updateSetting("Termination.TimeLimit", std::stod(argValue), E_SettingPriority::UserAPI);
        }
        catch(const std::exception&)
        {
            env->output->outputCritical(" Cannot read value for parameter 'timelimit'");
        }
    }

    // An option can be given both in shot_options and on the command line, as Pyomo does
    auto rejectOption = [&](const std::string& name)
    {
        if(std::find(rejectedOptions.begin(), rejectedOptions.end(), name) == rejectedOptions.end())
            rejectedOptions.push_back(name);
    };

    // Sets an option given as KEY=VALUE
    auto applyOption = [&](const std::string& ARG)
    {
        auto equalLocation = ARG.find('=');

        if(equalLocation == std::string::npos)
        {
            rejectOption(ARG);
            return;
        }

        auto settingName = ARG.substr(0, equalLocation);
        auto value = ARG.substr(equalLocation + 1, ARG.size());

        bool found = false;

        for(auto& S : solver.getSettingIdentifiers(E_SettingType::String))
        {
            if(settingName == S)
            {
                solver.updateSetting(settingName, value, E_SettingPriority::UserAPI);
                found = true;
                break;
            }
        }

        if(found)
            return;

        for(auto& S : solver.getSettingIdentifiers(E_SettingType::Boolean))
        {
            if(settingName == S)
            {
                if(auto booleanValue = Utilities::parseBoolean(value))
                    solver.updateSetting(settingName, *booleanValue, E_SettingPriority::UserAPI);
                else
                    env->output->outputCritical(" Cannot read boolean option in " + ARG);

                found = true;
                break;
            }
        }

        if(found)
            return;

        for(auto& S : solver.getSettingIdentifiers(E_SettingType::Integer))
        {
            if(settingName == S)
            {
                try
                {
                    solver.updateSetting(settingName, std::stoi(value), E_SettingPriority::UserAPI);
                }
                catch(const std::exception&)
                {
                    env->output->outputCritical(" Cannot read integer option in " + ARG);
                }

                found = true;
                break;
            }
        }

        if(found)
            return;

        for(auto& S : solver.getSettingIdentifiers(E_SettingType::Enum))
        {
            if(settingName == S)
            {
                try
                {
                    solver.updateSetting(settingName, std::stoi(value), E_SettingPriority::UserAPI);
                }
                catch(const std::exception&)
                {
                    env->output->outputCritical(" Cannot read integer option in " + ARG);
                }

                found = true;
                break;
            }
        }

        if(found)
            return;

        for(auto& S : solver.getSettingIdentifiers(E_SettingType::Double))
        {
            if(settingName == S)
            {
                try
                {
                    solver.updateSetting(settingName, std::stod(value), E_SettingPriority::UserAPI);
                }
                catch(const std::exception&)
                {
                    env->output->outputCritical(" Cannot read numeric option in " + ARG);
                }

                found = true;
                break;
            }
        }

        if(!found)
            rejectOption(settingName);
    };

#if HAS_AMPL
    // AMPL, and other interfaces using ASL such as Pyomo, pass the options in the environment variable shot_options.
    // These are read before the ones on the command line, so that the latter take precedence.
    if(useASL)
    {
        if(const char* AMPLOptions = std::getenv("shot_options"))
        {
            for(auto& option : Utilities::splitOptionsString(AMPLOptions))
                applyOption(option);
        }
    }
#endif

    for(auto& ARG : cmdl.pos_args())
    {
        // The positional arguments without '=' are the executable and problem file names
        if(ARG.find('=') != std::string::npos)
            applyOption(ARG);
    }

    // Need to set the log levels after we have read the options from file and console
    solver.updateLogLevels();

    if(!headerPrinted)
    {
        solver.outputSolverHeader();
        headerPrinted = true;
    }

    if(defaultOptionsGenerated)
    {
#ifdef SIMPLE_OUTPUT_CHARS
        env->output->outputInfo("-----------------------------------------------------------------------------------"
                                "-----------------------------------");
#else
        env->output->outputInfo("╶──────────────────────────────────────────────────────────────────────────────────"
                                "───────────────────────────────────╴");
#endif

        env->output->outputInfo("");
        env->output->outputInfo(fmt::format(" Default options file written to: {}", optionsFile.string()));
        env->output->outputInfo("");
    }

    if(!cmdl(1))
    {
        env->output->outputCritical(" No problem file specified.");
        env->output->outputCritical("");
        env->output->outputCritical(" Try 'SHOT --help' for more information.");

        // Generating the options documentation does not require a problem file
        if(cmdl["--docs"])
            return static_cast<int>(E_ExitCode::Success);

        return static_cast<int>(E_ExitCode::UsageError);
    }

    filename = cmdl[1];

    if(!fs::filesystem::exists(filename))
    {
        if(useASL && fs::filesystem::exists(filename + ".nl"))
        {
            filename += ".nl";
        }
        else
        {
            env->output->outputCritical(" Problem file " + filename + " not found!");
            return static_cast<int>(E_ExitCode::InputError);
        }
    }

    auto pointFile = cmdl("--evaluate-point").str();

    if((cmdl["--evaluate-point"] || cmdl("--evaluate-point")) && pointFile.empty())
    {
        env->output->outputCritical(" --evaluate-point requires a point file.");
        return static_cast<int>(E_ExitCode::UsageError);
    }

    env->pointEvaluationFile = pointFile;

    env->runRecord->interfaceName = useASL ? "AMPL (ASL)" : "command line";
    env->runRecord->commandLine.assign(argv, argv + argc);

    try
    {
        if(!solver.setProblem(filename))
            return static_cast<int>(E_ExitCode::InputError);
    }
    catch(const std::exception& e)
    {
        env->output->outputCritical(fmt::format(" Error when reading problem: {}", e.what()));
        return static_cast<int>(E_ExitCode::InputError);
    }

    // Check if we want to use the ASL calling format
    if(useASL && !((ES_ModelingSystem)solver.getSetting<int>("Input.ModelingSystem") == ES_ModelingSystem::AMPL))
    {
        env->output->outputCritical(" Error: Can only use parameter AMPL if the problem is a AMPL (.nl) file.");
        env->runRecord->finishRun(env, "failed");
        return static_cast<int>(E_ExitCode::UsageError);
    }

    if(!pointFile.empty())
    {
        try
        {
            reportPointEvaluation(env, pointFile);
        }
        catch(const std::exception& e)
        {
            env->output->outputCritical(fmt::format(" Error when evaluating point: {}", e.what()));
            env->runRecord->setException(e.what());
            env->runRecord->finishRun(env, "failed");
            return static_cast<int>(E_ExitCode::InputError);
        }

        env->runRecord->finishRun(env, "finished", "Point evaluated");
        return static_cast<int>(E_ExitCode::Success);
    }

    // Define result file locations

    std::string osrlFilename;
    if(cmdl("--osrl")) // Have specified a OSrL-file location
    {
        osrlFilename = cmdl("--osrl").str();
        resultFile = fs::filesystem::path(solver.getSetting<std::string>("Output.ResultPath"))
            / fs::filesystem::path(osrlFilename);
    }

    std::string trcFilename;
    if(cmdl("--trc")) // Have specified a trace-file location
    {
        trcFilename = cmdl("--trc").str();
        traceFile = fs::filesystem::path(solver.getSetting<std::string>("Output.ResultPath"))
            / fs::filesystem::path(trcFilename);
    }

    std::string solFilename;
    if(cmdl("--sol")) // Have specified an sol-file location
    {
        solFilename = cmdl("--sol").str();
        solFile = fs::filesystem::path(solver.getSetting<std::string>("Output.ResultPath"))
            / fs::filesystem::path(solFilename);
    }

    std::string gdxFilename;
    if(gdxFilename = solver.getSetting<std::string>("Output.GAMS.AlternateSolutionsFile");
        gdxFilename != "") // Have specified an gdx-file location
    {
        gdxFile = fs::filesystem::absolute(gdxFilename).string();
    }

    solver.outputProblemInstanceReport();
    solver.outputOptionsReport();

    if(!rejectedOptions.empty())
    {
        env->output->outputWarning("");
        env->output->outputWarning(" Unrecognized options (ignored, check spelling):");
        env->output->outputWarning("");

        for(auto& option : rejectedOptions)
        {
            auto dot = option.find('.');
            std::string newName = (dot == std::string::npos)
                ? ""
                : getRenamedSettingName(option.substr(0, dot), option.substr(dot + 1));

            env->output->outputWarning("  - " + option + (newName.empty() ? "" : " (renamed to " + newName + ")"));
        }

        env->output->outputWarning("");
        env->output->addReportedWarning(E_WarningType::OptionsUnrecognized, rejectedOptions);
    }

    try
    {
        if(!solver.solveProblem()) // Solve the problem
        {
            env->report->outputWarningReport();
            return static_cast<int>(E_ExitCode::SolverError);
        }
    }
    catch(const std::exception& e) // E.g. the exception of a failed callback
    {
        env->output->outputCritical(fmt::format(" Error when solving problem: {}", e.what()));
        return static_cast<int>(E_ExitCode::SolverError);
    }

    solver.outputSolutionReport();

    env->output->outputInfo("");

#ifdef SIMPLE_OUTPUT_CHARS
    env->output->outputInfo("-----------------------------------------------------------------------------------"
                            "-----------------------------------");
#else
    env->output->outputInfo("╶──────────────────────────────────────────────────────────────────────────────────"
                            "───────────────────────────────────╴");
#endif

    env->output->outputInfo("");

    // Failing to write a result file is reported in the exit code, but the remaining files are still written
    bool outputFailed = false;

    std::string osrl = solver.getResultsOSrL();

    if(resultFile.empty())
    {
        fs::filesystem::path resultPath(solver.getSetting<std::string>("Output.ResultPath"));
        resultPath /= solver.getSetting<std::string>("Input.ProblemName");
        resultPath = resultPath.replace_extension(".osrl");

        if(!Utilities::writeStringToFile(resultPath.string(), osrl))
        {
            env->output->outputCritical(" Error when writing OSrL file to: " + resultPath.string());
            outputFailed = true;
        }
        else
            env->output->outputInfo(" Results written to: " + resultPath.string());
    }
    else
    {
        if(!Utilities::writeStringToFile(resultFile.string(), osrl))
        {
            env->output->outputCritical(" Error when writing OSrL file to: " + resultFile.string());
            outputFailed = true;
        }
        else
            env->output->outputInfo(" Results written to: " + resultFile.string());
    }

    // The GAMS interface only writes the alternative solutions, i.e., when there is more than one solution
    if(gdxFilename != "" && solver.getPrimalSolutions().size() > 1 && fs::filesystem::exists(gdxFile))
        env->output->outputInfo("                     " + gdxFile.string());

    if(cmdl["--trc"] || cmdl("--trc"))
    {
        std::string trace = solver.getResultsTrace();

        if(traceFile.empty())
        {
            fs::filesystem::path tracePath(solver.getSetting<std::string>("Output.ResultPath"));
            tracePath /= solver.getSetting<std::string>("Input.ProblemName");
            tracePath = tracePath.replace_extension(".trc");

            if(!Utilities::writeStringToFile(tracePath.string(), trace))
            {
                env->output->outputCritical(" Error when writing trace file: " + tracePath.string());
                outputFailed = true;
            }
            else
                env->output->outputInfo("                     " + tracePath.string());
        }
        else
        {
            if(!Utilities::writeStringToFile(traceFile.string(), trace))
            {
                env->output->outputCritical(" Error when writing trace file: " + traceFile.string());
                outputFailed = true;
            }
            else
                env->output->outputInfo("                     " + traceFile.string());
        }
    }

    if(cmdl["--sol"] || cmdl("--sol") || useASL)
    {
        std::string sol = solver.getResultsSol();

        if(solFile.empty())
        {
            fs::filesystem::path solPath(filename);
            solPath = solPath.replace_extension(".sol");

            if(!Utilities::writeStringToFile(solPath.string(), sol))
            {
                env->output->outputCritical(" Error when writing AMPL sol file: " + solPath.string());
                outputFailed = true;
            }
            else
                env->output->outputInfo("                     " + solPath.string());
        }
        else
        {
            if(!Utilities::writeStringToFile(solFile.string(), sol))
            {
                env->output->outputCritical(" Error when writing AMPL sol file: " + solFile.string());
                outputFailed = true;
            }
            else
                env->output->outputInfo("                     " + solFile.string());
        }
    }

    env->output->outputInfo(" Log written to:     " + logFile.string());

    if(solver.getSetting<bool>("Output.Debug.Enable"))
    {
        auto debugDirectory = fs::filesystem::path(solver.getSetting<std::string>("Output.Debug.Path"));
        env->output->outputInfo(" Debug directory:    " + debugDirectory.string());
    }

    env->output->outputInfo("");

    env->results = NULL;
    env->problem = NULL;
    env->reformulatedProblem = NULL;
    env->modelingSystem = NULL;
    env->dualSolver = NULL;
    env->primalSolver = NULL;
    env->settings = NULL;
    env->output = NULL;
    env->report = NULL;
    env->tasks = NULL;
    env->timing = NULL;
    env->callbacks = NULL;
    env->rootsearchMethod = NULL;

    return static_cast<int>(outputFailed ? E_ExitCode::OutputError : E_ExitCode::Success);
}
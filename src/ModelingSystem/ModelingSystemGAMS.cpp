/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Stefan Vigerske, GAMS Development Corp.
   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "ModelingSystemGAMS.h"

#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Timing.h"
#include "../Utilities.h"
#include "../Enums.h"

#include "../Model/Problem.h"

#include "GamsNLinstr.h"
#ifdef GAMS_BUILD
#include "GamsLicensing.h"
#include "GamsHSLInit.h"
#include "gevlice.h" // for conopt and gurobi license setup
#endif

#ifdef HAS_GUROBI
#include "gurobi_c++.h"
#endif

#if defined(_WIN32)
#define WEXITSTATUS(x) (x)
#endif

#include <cstdio> // for tmpnam()
#include <cstdlib> // for mkdtemp()
#include <climits>
#include <fstream>

#ifdef HAS_STD_FILESYSTEM
#include <filesystem>
namespace fs = std;
#endif

#ifdef HAS_STD_EXPERIMENTAL_FILESYSTEM
#include <experimental/filesystem>
namespace fs = std::experimental;
#endif

namespace SHOT
{

ModelingSystemGAMS::ModelingSystemGAMS(EnvironmentPtr envPtr)
    : IModelingSystem(envPtr)
    , modelingObject(nullptr)
    , modelingEnvironment(nullptr)
    , auditLicensing(nullptr)
    , createdtmpdir(false)
    , createdgmo(false)
{
}

void ModelingSystemGAMS::setModelingObject(gmoHandle_t gmo)
{
    nlpLicenseState.reset();
    modelingObject = gmo;
    modelingEnvironment = (gevHandle_t)gmoEnvironment(gmo);

    createAuditLicensing();
}

ModelingSystemGAMS::~ModelingSystemGAMS()
{
    clearGAMSObjects();

    if(createdgmo)
    {
        gmoLibraryUnload();
        gevLibraryUnload();
        palLibraryUnload();
    }
}

void ModelingSystemGAMS::updateSettings(SettingsPtr settings)
{
    assert(modelingEnvironment != nullptr);
    assert(modelingObject != nullptr);

#ifdef GAMS_BUILD
    assert(auditLicensing != nullptr);

    /* if IPOPTH is licensed, use MA27, otherwise Mumps */
    if(GAMScheckIpoptLicense(auditLicensing, false))
    {
        GamsHSLInit();
        env->settings->updateSetting(
            "Subsolver.Ipopt.LinearSolver", static_cast<int>(ES_IpoptSolver::ma27), E_SettingPriority::Default);
    }
    else
        env->settings->updateSetting(
            "Subsolver.Ipopt.LinearSolver", static_cast<int>(ES_IpoptSolver::mumps), E_SettingPriority::Default);
#endif

    // Process GAMS options.
    // We do not want to use GAMS defaults if called on a gms file, in which case we would have created our own GMO.
    if(!createdgmo)
    {
        // Sets time limit
        env->settings->updateSetting(
            "Termination.TimeLimit", gevGetDblOpt(modelingEnvironment, gevResLim), E_SettingPriority::OptionsFile);
        env->output->outputDebug(
            fmt::format(" Time limit set to {} by GAMS", env->settings->getSetting<double>("Termination.TimeLimit")));

        // Sets iteration limit, if different than SHOT default
        if(gevGetIntOpt(modelingEnvironment, gevIterLim) < INT_MAX)
        {
            env->settings->updateSetting("Termination.IterationLimit", gevGetIntOpt(modelingEnvironment, gevIterLim),
                E_SettingPriority::OptionsFile);
            env->output->outputDebug(fmt::format(
                " Iteration limit set to {} by GAMS", env->settings->getSetting<int>("Termination.IterationLimit")));
        }
        else
        {
            env->settings->updateSetting("Termination.IterationLimit", SHOT_INT_MAX);
        }

        // Sets absolute objective gap tolerance
        env->settings->updateSetting("Termination.ObjectiveGap.Absolute", gevGetDblOpt(modelingEnvironment, gevOptCA),
            E_SettingPriority::OptionsFile);
        env->output->outputDebug(fmt::format(" Absolute termination tolerance set to {} by GAMS",
            env->settings->getSetting<double>("Termination.ObjectiveGap.Absolute")));

        // Sets relative objective gap tolerance
        env->settings->updateSetting("Termination.ObjectiveGap.Relative", gevGetDblOpt(modelingEnvironment, gevOptCR),
            E_SettingPriority::OptionsFile);
        env->output->outputDebug(fmt::format(" Relative termination tolerance set to {} by GAMS",
            env->settings->getSetting<double>("Termination.ObjectiveGap.Relative")));

        // Sets cutoff value for dual solver
        if(gevGetIntOpt(modelingEnvironment, gevUseCutOff) == 1)
        {
            env->settings->updateSetting("Dual.MIP.CutOff.UseInitialValue", true);
            env->settings->updateSetting("Dual.MIP.CutOff.InitialValue", gevGetDblOpt(modelingEnvironment, gevCutOff),
                E_SettingPriority::OptionsFile);
        }

        // Sets node limit for dual solver
        if(gevGetIntOpt(modelingEnvironment, gevNodeLim) > 0)
        {
            env->settings->updateSetting(
                "Dual.MIP.NodeLimit", gevGetIntOpt(modelingEnvironment, gevNodeLim), E_SettingPriority::OptionsFile);
        }

        // Sets the number of threads
        // gevThreadsRaw >= 0 from GAMS have the same meaning in SHOT for Dual.MIP.NumberOfThreads
        // for gevThreadsRaw < 0, use gevThreads() to translate to number of processors to use
        // for Primal.FixedInteger.NumberOfThreads, overwrite the default (1; not 0:automatic) only if nthreads > 1
        int nthreads = gevGetIntOpt(modelingEnvironment, gevThreadsRaw);
        if(nthreads < 0)
            nthreads = gevThreads(modelingEnvironment);
        env->settings->updateSetting("Dual.MIP.NumberOfThreads", nthreads, E_SettingPriority::OptionsFile);
        env->output->outputDebug(fmt::format(
            " MIP number of threads set to {} by GAMS", env->settings->getSetting<int>("Dual.MIP.NumberOfThreads")));
        if(nthreads > 1)
        {
            env->settings->updateSetting(
                "Primal.FixedInteger.NumberOfThreads", nthreads, E_SettingPriority::OptionsFile);
            env->output->outputDebug(fmt::format(" NLP number of threads set to {} by GAMS",
                env->settings->getSetting<int>("Primal.FixedInteger.NumberOfThreads")));
        }

#ifdef GAMS_BUILD
        // if GAMS/CONOPT licensed, then use SHOT's interface to CONOPT by default
        // otherwise SHOT will use its interface to Ipopt
        if(GAMScheckCONOPTLicense(auditLicensing, true))
            env->settings->updateSetting(
                "Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Conopt), E_SettingPriority::Default);

        // The default MIP solver is Gurobi. If no GAMS/Gurobi license is available, then change the default to CPLEX.
        // Further below, it may be changed again if no GAMS/CPLEX license is available.
        // If we change it to CPLEX here, but the user sets Gurobi, then the user needs to have a Gurobi license.
        assert(env->settings->getSetting<int>("Dual.MIP.Solver") == (int)ES_MIPSolver::Gurobi);
        if(!GAMScheckGurobiLicense(auditLicensing, true))
            env->settings->updateSetting(
                "Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Cplex), E_SettingPriority::Default);
#endif
    }

    if(gmoOptFile(modelingObject) > 0) // GAMS provides an option file
    {
        gmoNameOptFile(modelingObject, buffer);
        if(fs::filesystem::exists(buffer))
        {
            env->output->outputDebug(" Reading options from " + std::string(buffer));
            try
            {
                std::string fileContents = Utilities::getFileAsString(buffer);
                settings->readSettingsFromString(fileContents);
                settings->updateSetting("Input.OptionsFile", std::string(buffer));
            }
            catch(std::exception& e)
            {
                env->output->outputError(" Error when reading GAMS options file " + std::string(buffer), e.what());
                throw std::logic_error("Cannot read GAMS options file.");
            }
        }
        else /* in GAMS, solvers don't stop if the options file is not present */
            env->output->outputError(" Error: Options file " + std::string(buffer) + " not found.");
    }

    env->output->setLogLevels(static_cast<E_LogLevel>(settings->getSetting<int>("Output.Console.LogLevel")),
        static_cast<E_LogLevel>(settings->getSetting<int>("Output.File.LogLevel")));

#ifdef GAMS_BUILD
    /* if CPLEX is set, then check whether GAMS/CPLEX license is present */
    if(env->settings->getSetting<int>("Dual.MIP.Solver") == (int)ES_MIPSolver::Cplex)
    {
        /* sometimes we would also allow a solver if demo-sized problem, but we don't know how large the MIPs will
         * be */
        if(!GAMScheckCPLEXLicense(auditLicensing, true))
        {
            int numsos1, numsos2, nzsos;
            gmoGetSosCounts(modelingObject, &numsos1, &numsos2, &nzsos);
            if(numsos1 > 0 || numsos2 > 0)
            {
                env->output->outputInfo(
                    " CPLEX chosen as MIP solver, but no GAMS/CPLEX license available. Changing to CBC.");
                env->settings->updateSetting(
                    "Dual.MIP.Solver", (int)ES_MIPSolver::Cbc, E_SettingPriority::SolverCompatibility);
            }
            else
            {
                env->output->outputInfo(
                    " CPLEX chosen as MIP solver, but no GAMS/CPLEX license available. Changing to HiGHS.");
                env->settings->updateSetting(
                    "Dual.MIP.Solver", (int)ES_MIPSolver::Highs, E_SettingPriority::SolverCompatibility);
            }
        }
    }
#endif
}
E_ProblemCreationStatus ModelingSystemGAMS::createProblem(
    ProblemPtr& problem, const std::string& filename, const E_GAMSInputSource& inputSource)
{
    if(!fs::filesystem::exists(filename))
    {
        env->output->outputError(" File \"" + filename + "\" does not exist.");

        return (E_ProblemCreationStatus::FileDoesNotExist);
    }

    // Reading the model, which for a problem file includes compiling it and checking the license in GAMS, is part of
    // the problem initialization as in the other modeling systems, but timed separately as well since it is mostly
    // spent in GAMS and can take a large part of the time limit
    env->timing->startTimer("ProblemInitialization");
    env->timing->startTimer("ProblemInitializationGAMS");

    try
    {
        if(inputSource == E_GAMSInputSource::ProblemFile)
        {
            createModelFromProblemFile(filename);

            env->settings->updateSetting("Input.ModelingSystem", static_cast<int>(ES_ModelingSystem::GAMS));
        }
        else if(inputSource == E_GAMSInputSource::GAMSModel)
        {
            createModelFromGAMSModel(filename);

            env->settings->updateSetting("Input.ModelingSystem", static_cast<int>(ES_ModelingSystem::GAMS));
        }
    }
    catch(const std::exception& e)
    {
        env->output->outputError(fmt::format(" Error when reading GAMS model from \"{}\".\n {}", filename, e.what()));

        env->timing->stopTimer("ProblemInitializationGAMS");
        env->timing->stopTimer("ProblemInitialization");
        return (E_ProblemCreationStatus::Error);
    }

    env->timing->stopTimer("ProblemInitializationGAMS");

    // The problem initialization timer is still running, and is stopped when the problem has been created
    return createProblem(problem);
}

E_ProblemCreationStatus ModelingSystemGAMS::createProblem(ProblemPtr& problem)
{
    env->timing->startTimer("ProblemInitialization");

    assert(modelingObject != nullptr);
    assert(modelingEnvironment != nullptr);

    /* reformulate objective variable out of model, if possible */
    gmoObjReformSet(modelingObject, 1);
    gmoObjStyleSet(modelingObject, gmoObjType_Fun);
    gmoMinfSet(modelingObject, SHOT_DBL_MIN);
    gmoPinfSet(modelingObject, SHOT_DBL_MAX);
    gmoIndexBaseSet(modelingObject, 0);

#if GMOAPIVERSION >= 21
    int qextractalg = env->settings->getSetting<int>("ModelingSystem.GAMS.QExtractAlg");
#if GMOAPIVERSION < 25
    // The concurrent extraction algorithm is only available in newer GAMS versions
    if(qextractalg == 3)
    {
        env->output->outputWarning(" The concurrent quadratic extraction algorithm requires a newer GAMS version. "
                                   "Using the automatic choice instead.");
        qextractalg = 0;
    }
#endif
    gmoQExtractAlgSet(modelingObject, qextractalg);
#endif
#if GMOAPIVERSION >= 28
    gmoQExtractDenseSwitchFactorSet(
        modelingObject, env->settings->getSetting<double>("ModelingSystem.GAMS.QExtractDenseSwitchFactor"));
    gmoQExtractDenseSwitchLogSet(
        modelingObject, (int)env->settings->getSetting<bool>("ModelingSystem.GAMS.QExtractDenseSwitchLog"));
#endif
    gmoUseQSet(modelingObject, 1);
#if GMOAPIVERSION >= 25
    char msg[2 * GMS_SSSIZE];
    double qtime;
    INT64 qwin_3pass;
    INT64 qwin_dblfwd;
    gmoGetQMakerStats(modelingObject, buffer, &qtime, &qwin_3pass, &qwin_dblfwd);
    snprintf(msg, sizeof(msg), " Extraction of quadratics (%s algorithm): %.2fs", buffer, qtime);
    if(qextractalg == 3)
        snprintf(msg + strlen(msg), sizeof(msg) - strlen(msg),
            " (ThreePass fastest on %ld equations, DoubleForward fastest on %ld equations)", (long)qwin_3pass,
            (long)qwin_dblfwd);
    env->output->outputDebug(msg);
#endif

#if GMOAPIVERSION >= 22
    if(gmoNZ64(modelingObject) > INT_MAX)
    {
        env->output->outputError(" Problems with more than 2^31 nonzeros not supported by SHOT.");
        return (E_ProblemCreationStatus::CapabilityProblem);
    }
#endif

#if GMOAPIVERSION >= 23
    if(gmoMaxQNZ64(modelingObject) > INT_MAX)
    {
        env->output->outputError(
            " Problems with more than 2^31 nonzeros in a quadratic coefficients matrix not supported by SHOT.");
        return (E_ProblemCreationStatus::CapabilityProblem);
    }
#endif

#if GEVAPIVERSION >= 10
    if(gevGetIntOpt(modelingEnvironment, gevRequestMarginals) == 2)
    {
        gevLogStat(modelingEnvironment,
            "Capability error: SHOT does not provide dual solutions, but requestMarginals has been set to 2.");
        return (E_ProblemCreationStatus::CapabilityProblem);
    }
#endif

    try
    {
        gmoNameInput(modelingObject, buffer);
        problem->name = buffer;

        /* copyVariables and copyConstraints only return false if there was an unsupported variable or equation type
         * or there were no variables or no equations all cases are SHOT capability problems
         */

        if(!copyVariables(problem))
        {
            env->timing->stopTimer("ProblemInitialization");
            return (E_ProblemCreationStatus::CapabilityProblem);
        }

        if(!copyObjectiveFunction(problem))
        {
            env->timing->stopTimer("ProblemInitialization");
            return (E_ProblemCreationStatus::ErrorInObjective);
        }

        if(!copyConstraints(problem))
        {
            env->timing->stopTimer("ProblemInitialization");
            return (E_ProblemCreationStatus::CapabilityProblem);
        }

        if(!copyLinearTerms(problem))
        {
            env->timing->stopTimer("ProblemInitialization");
            return (E_ProblemCreationStatus::ErrorInConstraints);
        }

        if(!copyQuadraticTerms(problem))
        {
            env->timing->stopTimer("ProblemInitialization");
            return (E_ProblemCreationStatus::ErrorInConstraints);
        }

        if(!copyNonlinearExpressions(problem))
        {
            env->timing->stopTimer("ProblemInitialization");
            return (E_ProblemCreationStatus::ErrorInConstraints);
        }

        if(!copySOS(problem))
        {
            env->timing->stopTimer("ProblemInitialization");
            return (E_ProblemCreationStatus::ErrorInConstraints);
        }

        problem->finalize();
    }
    catch(const OperationNotImplementedException& e)
    {
        env->output->outputError(" Capability problem when creating problem from GAMS object: ");
        env->output->outputError(e.what());
        env->timing->stopTimer("ProblemInitialization");
        return (E_ProblemCreationStatus::CapabilityProblem);
    }
    catch(const std::exception& e)
    {
        env->output->outputError(" Error when creating problem from GAMS object.", e.what());

        env->timing->stopTimer("ProblemInitialization");
        return (E_ProblemCreationStatus::Error);
    }

    env->timing->stopTimer("ProblemInitialization");
    return (E_ProblemCreationStatus::NormalCompletion);
}

void ModelingSystemGAMS::createModelFromProblemFile(const std::string& filename)
{
    char messageBuffer[GMS_SSSIZE];
    int rc;

    assert(modelingObject == nullptr);
    assert(modelingEnvironment == nullptr);

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        tmpdirname = Utilities::createTemporaryDirectory(
            "SHOT_GAMS_", env->settings->getSetting<std::string>("Output.Debug.Path"));
    else
        tmpdirname = Utilities::createTemporaryDirectory("SHOT_GAMS_");

    if(tmpdirname == "")
        throw std::logic_error("Could not create temporary directory.");

    createdtmpdir = true;

    /* create empty convert options file */
    std::ofstream convertopt((fs::filesystem::path(tmpdirname) / "convert.opt").string(), std::ios::out);

    if(!convertopt.good())
    {
        throw std::logic_error("Could not create convert options file.");
    }

    convertopt << " " << std::endl;
    convertopt.close();

    /* call GAMS with convert solver to get compiled model instance in temporary directory
     * we set lo=3 so that we get lo=3 into the gams control file, which is useful for showing the log of GAMS (NLP)
     * solvers later but since we don't want to see the stdout output from gams here, we redirect stdout to
     * /dev/null for this gams call
     */
    std::string gamscall;
#ifdef GAMSDIR
    gamscall = (fs::filesystem::path(GAMSDIR) / "gams").string();
#else
    gamscall = "gams";
#endif
    gamscall += " \"" + filename + "\"";
    gamscall += " SOLVER=CONVERT PF4=0 SOLPRINT=0 LIMCOL=0 LIMROW=0 PC=2";
    gamscall += " SCRDIR=" + tmpdirname;
    gamscall += " OUTPUT=" + (fs::filesystem::path(tmpdirname) / "listing").string();
    gamscall += " OPTFILE=1 OPTDIR=" + tmpdirname;
    gamscall += " LO=3 > " + (fs::filesystem::path(tmpdirname) / "gamsconvert.log").string();
    // printf(gamscall.c_str()); fflush(stdout);

    rc = system(gamscall.c_str());
    switch(WEXITSTATUS(rc))
    {
    case 0: /* Normal return */
        break;

    case 2: /* Compilation error */
    case 3: /* Execution error */
    {
        std::string msg;

        if(WEXITSTATUS(rc) == 2)
            msg = "GAMS call returned with compilation error:\n";
        else
            msg = "GAMS call returned with execution error:\n";

        std::ifstream lst((fs::filesystem::path(tmpdirname) / "listing").string());
        std::string line;
        while(lst.good() && !lst.eof())
        {
            getline(lst, line);
            if(line.find("****") == 0 && line != "**** FILE SUMMARY")
            {
                msg.append(1, '\n');
                msg.append(1, ' ');
                msg += line;
            }
        }

        msg.append(1, '\n');

        throw std::logic_error(msg);
        break;
    }

    default:
    {
        std::string msg;

        switch(WEXITSTATUS(rc))
        {
        case 4: /* System limits reached */
            msg = "GAMS call returned with system limits reached.";
            break;
        case 5: /* File error */
            msg = "GAMS call returned with file error.";
            break;
        case 6: /* Parameter */
            msg = "GAMS call returned with parameter error.";
            break;
        case 7: /* Licensing error */
            msg = "GAMS call returned with licensing error.";
            break;
        case 8: /* System error */
            msg = "GAMS call returned with system error.";
            break;
        case 9: /* GAMS could not be started */
            msg = "GAMS could not be started.";
            break;
        case 10: /* out of memory */
            msg = "GAMS ran out of memory.";
            break;
        case 11: /* out of disk */
            msg = "GAMS ran out of disk space.";
            break;
        default: /* other errors, I don't want to handle each of them here... */
            snprintf(messageBuffer, sizeof(messageBuffer),
                "GAMS call returned with exit code %d (see also "
                "https://www.gams.com/latest/docs/UG_GAMSReturnCodes.html#UG_GAMSReturnCodes_ListOfErrorCodes).",
                WEXITSTATUS(rc));
            msg = messageBuffer;
            break;
        }

        std::ifstream log((fs::filesystem::path(tmpdirname) / "gamsconvert.log").string());
        std::string line;
        msg += " GAMS log:\n";
        while(log.good() && !log.eof())
        {
            getline(log, line);
            msg.append(1, '\n');
            msg.append(1, ' ');
            msg += line;
        }

        throw std::logic_error(msg);
    }
    }

    createModelFromGAMSModel((fs::filesystem::path(tmpdirname) / "gamscntr.dat").string());

    /* since we ran convert with options file, GMO now stores convert.opt as options file, which we don't want to
     * use as a SHOT options file */
    gmoOptFileSet(modelingObject, 0);

    /* do not have GEV catch SIGINT, as with this setup we would not pass this signal on to SHOT */
    gevTerminateUninstall(modelingEnvironment);
}

void ModelingSystemGAMS::createModelFromGAMSModel(const std::string& filename)
{
    char messageBuffer[GMS_SSSIZE];

    /* initialize GMO and GEV libraries */
#ifdef GAMSDIR
    if(!gmoCreateDD(&modelingObject, GAMSDIR, messageBuffer, sizeof(messageBuffer))
        || !gevCreateDD(&modelingEnvironment, GAMSDIR, messageBuffer, sizeof(messageBuffer)))
#else
    if(!gmoCreate(&modelingObject, messageBuffer, sizeof(messageBuffer))
        || !gevCreate(&modelingEnvironment, messageBuffer, sizeof(messageBuffer)))
#endif
        throw std::logic_error(messageBuffer);

    createdgmo = true;

    /* load control file */
    if(gevInitEnvironmentLegacy(modelingEnvironment, filename.c_str()))
    {
        gmoFree(&modelingObject);
        gevFree(&modelingEnvironment);
        throw std::logic_error("Could not load control file loadgms.tmp/gamscntr.dat.");
    }

    if(gmoRegisterEnvironment(modelingObject, modelingEnvironment, messageBuffer))
    {
        gmoFree(&modelingObject);
        gevFree(&modelingEnvironment);
        throw std::logic_error(std::string("Error registering GAMS Environment: ") + messageBuffer);
    }

    if(gmoLoadDataLegacy(modelingObject, messageBuffer))
    {
        gmoFree(&modelingObject);
        gevFree(&modelingEnvironment);
        throw std::logic_error("Could not load model data.");
    }

    createAuditLicensing();
}

void ModelingSystemGAMS::createAuditLicensing()
{
    assert(auditLicensing == nullptr);

    char msg[GMS_SSSIZE];
#ifdef GAMSDIR
    if(!palCreateD(&auditLicensing, GAMSDIR, msg, sizeof(msg)))
#else
    if(!palCreate(&auditLicensing, msg, sizeof(msg)))
#endif
        throw std::logic_error(msg);

    char buf[80];
    palLicenseRegisterGAMS(auditLicensing, 1, gevGetStrOpt(modelingEnvironment, "License1", buf));
    palLicenseRegisterGAMS(auditLicensing, 2, gevGetStrOpt(modelingEnvironment, "License2", buf));
    palLicenseRegisterGAMS(auditLicensing, 3, gevGetStrOpt(modelingEnvironment, "License3", buf));
    palLicenseRegisterGAMS(auditLicensing, 4, gevGetStrOpt(modelingEnvironment, "License4", buf));
    palLicenseRegisterGAMS(auditLicensing, 5, gevGetStrOpt(modelingEnvironment, "License5", buf));
    palLicenseRegisterGAMS(auditLicensing, 6, gevGetStrOpt(modelingEnvironment, "License6", buf));
    palLicenseRegisterGAMS(auditLicensing, 7, gevGetStrOpt(modelingEnvironment, "License7", buf));
    palLicenseRegisterGAMS(auditLicensing, 8, gevGetStrOpt(modelingEnvironment, "License8", buf));
    palLicenseRegisterGAMSDone(auditLicensing);

    palLicenseCheck(auditLicensing, gmoM(modelingObject), gmoN(modelingObject), gmoNZ(modelingObject),
        gmoNLNZ(modelingObject), gmoNDisc(modelingObject));
}

// Get license code for CONOPT, if a GAMS/CONOPT license is available
// Returns true if a GAMS/CONOPT license is available, false otherwise.
bool ModelingSystemGAMS::getConoptLicense([[maybe_unused]] int& int1, [[maybe_unused]] int& int2,
    [[maybe_unused]] int& int3, [[maybe_unused]] std::string& text)
{
#ifdef GAMS_BUILD
    if(!GAMScheckCONOPTLicense(auditLicensing, true))
        return false;

    int1 = CONOPT_LICENSE_INT_1;
    int2 = CONOPT_LICENSE_INT_2;
    int3 = CONOPT_LICENSE_INT_3;
    text = CONOPT_LICENSE_TEXT;

    return true;
#else
    return false;
#endif
}

#ifdef HAS_GUROBI
void ModelingSystemGAMS::setGurobiLicense([[maybe_unused]] GRBEnv& env)
{
#ifdef GAMS_BUILD
    if(!GAMScheckGurobiLicense(auditLicensing, true))
        return;

    int corelimit = palLicensedCoreLimit(auditLicensing);
    if(corelimit > 0)
        env.set(GRB_IntParam_ThreadLimit, corelimit);

    env.set("GURO_PAR_ISVNAME", GUROBI_ISV_NAME);
    env.set("GURO_PAR_ISVAPPNAME", GUROBI_ISV_APPNAME);
    env.set("GURO_PAR_ISVKEY", GUROBI_ISV_KEY);
    env.set("GURO_PAR_ISVEXPIRATION", std::to_string(GUROBI_ISV_EXPIRATION));
#endif
}
#endif

VectorDouble ModelingSystemGAMS::getStartingPoint()
{
    if(modelingObject == nullptr)
        return { };

    // The levels of the variables
    VectorDouble point(gmoN(modelingObject));
    gmoGetVarL(modelingObject, point.data());
    return (point);
}

void ModelingSystemGAMS::finalizeSolution()
{
    ResultsPtr r = env->results;
    assert(r != nullptr);
#ifndef NDEBUG
    bool haveSolution = false;
#endif

    // set primal solution and model status
    if(r->hasPrimalSolution())
    {
        gmoSetSolutionPrimal(modelingObject, &r->primalSolution[0]);
#ifndef NDEBUG
        haveSolution = true;
#endif
    }
    else
    {
        gmoModelStatSet(modelingObject, gmoModelStat_NoSolutionReturned);
    }

    // set model status
    switch(r->getModelReturnStatus())
    {
    /*case E_ModelReturnStatus::OptimalLocal:
        gmoModelStatSet(
            modelingObject, gmoNDisc(modelingObject) > 0 ? gmoModelStat_Integer : gmoModelStat_OptimalLocal);
        break; */
    case E_ModelReturnStatus::OptimalGlobal:
        gmoModelStatSet(modelingObject, gmoModelStat_OptimalGlobal);
        break;
    case E_ModelReturnStatus::FeasibleSolution:
        if(env->problem->properties.isDiscrete)
            gmoModelStatSet(modelingObject, gmoModelStat_Integer);
        else
            gmoModelStatSet(modelingObject, gmoModelStat_Feasible);
        break;
    case E_ModelReturnStatus::InfeasibleLocal:
        assert(!haveSolution);
        gmoModelStatSet(modelingObject, gmoModelStat_InfeasibleLocal);
        break;
    case E_ModelReturnStatus::InfeasibleGlobal:
        assert(!haveSolution);
        gmoModelStatSet(modelingObject, gmoModelStat_InfeasibleGlobal);
        break;
    case E_ModelReturnStatus::Unbounded:
        gmoModelStatSet(modelingObject, gmoModelStat_Unbounded);
        break;
    case E_ModelReturnStatus::UnboundedNoSolution:
        gmoModelStatSet(modelingObject, gmoModelStat_UnboundedNoSolution);
        break;
    case E_ModelReturnStatus::NoSolutionReturned:
        gmoModelStatSet(modelingObject, gmoModelStat_NoSolutionReturned);
        break;
    case E_ModelReturnStatus::ErrorUnknown:
        gmoModelStatSet(modelingObject, gmoModelStat_ErrorUnknown);
        break;
    case E_ModelReturnStatus::NotSet:
    case E_ModelReturnStatus::ErrorNoSolution:
        gmoModelStatSet(modelingObject, gmoModelStat_ErrorNoSolution);
    };

    // A constrained nonlinear system has no objective, so a feasible point solves it
    if(gmoModelType(modelingObject) == gmoProc_cns && r->hasPrimalSolution()
        && (r->getModelReturnStatus() == E_ModelReturnStatus::OptimalGlobal
            || r->getModelReturnStatus() == E_ModelReturnStatus::FeasibleSolution))
    {
        gmoModelStatSet(modelingObject, gmoModelStat_Solved);
    }

    // set solve status and possibly change model status
    switch(r->terminationReason)
    {
    case E_TerminationReason::IterationLimit:
        gmoSolveStatSet(modelingObject, gmoSolveStat_Iteration);
        break;
    case E_TerminationReason::TimeLimit:
        gmoSolveStatSet(modelingObject, gmoSolveStat_Resource);
        break;
    case E_TerminationReason::UserAbort:
        gmoSolveStatSet(modelingObject, gmoSolveStat_User);
        break;
    case E_TerminationReason::InfeasibleProblem:
    case E_TerminationReason::UnboundedProblem:
    case E_TerminationReason::ConstraintTolerance:
    case E_TerminationReason::AbsoluteGap:
    case E_TerminationReason::RelativeGap:
        gmoSolveStatSet(modelingObject, gmoSolveStat_Normal);
        break;
    case E_TerminationReason::ObjectiveStagnation:
    case E_TerminationReason::NoDualCutsAdded:
        gmoSolveStatSet(modelingObject, gmoSolveStat_Solver);
        break;
    case E_TerminationReason::Error:
    case E_TerminationReason::NumericIssues:
        gmoSolveStatSet(modelingObject, gmoSolveStat_SolverErr);
        break;
    case E_TerminationReason::NotTerminated:
        gmoSolveStatSet(modelingObject, gmoSolveStat_Normal);
        break;
    }

    gmoCompleteSolution(modelingObject);

    // set some more statistics, etc
    gmoSetHeadnTail(modelingObject, gmoTmipbest, r->getGlobalDualBound());
#if GMOAPIVERSION >= 30
    gmoSetHeadnTail(modelingObject, gmoTrelgap, r->getRelativeGlobalObjectiveGap());
#endif
    // There are no iterations if SHOT terminated before solving the problem, e.g., since bound tightening showed that
    // it is infeasible
    gmoSetHeadnTail(
        modelingObject, gmoHiterused, r->getNumberOfIterations() > 0 ? r->getCurrentIteration()->iterationNumber : 0);
    // TODO this seems to be 0: gmoSetHeadnTail(modelingObject, gmoHiterused,
    // env->solutionStatistics.numberOfIterations);
    gmoSetHeadnTail(modelingObject, gmoHresused, env->timing->getElapsedTime("Total"));
    gmoSetHeadnTail(modelingObject, gmoTmipnod, env->solutionStatistics.numberOfExploredNodes);

    // if we created the GMO object due to starting from a .gms or .dat file, then we should write the solution into
    // a GAMS solution file (though it's probably of no interest if started from .gms and starting from .dat has
    // been removed here)
    if(createdgmo)
        gmoUnloadSolutionLegacy(modelingObject);

    // write alternate solutions to GDX file, if requested
    std::string solfile = env->settings->getSetting<std::string>("Output.GAMS.AlternateSolutionsFile");

    if(!solfile.empty() && r->primalSolutions.size() > 1)
    {
        int solnvarsym;

        if(gmoCheckSolPoolUEL(modelingObject, "soln_shot_p", &solnvarsym))
        {
            env->output->outputError(
                " Solution pool scenario label 'soln_shot_p' contained in model dictionary. Cannot "
                "dump merged solutions pool.");
        }
        else
        {
            void* handle;
            bool error = false;

            handle = gmoPrepareSolPoolMerge(
                modelingObject, solfile.c_str(), static_cast<int>(r->primalSolutions.size()) - 1, "soln_shot_p");

            if(handle != NULL)
            {
                for(int k = 0; k < solnvarsym && !error; k++)
                {
                    gmoPrepareSolPoolNextSym(modelingObject, handle);

                    for(size_t i = 1; i < r->primalSolutions.size(); ++i)
                    {
                        gmoSetVarL(modelingObject, &r->primalSolutions[i].point[0]);

                        if(gmoUnloadSolPoolSolution(modelingObject, handle, static_cast<int>(i) - 1))
                        {
                            env->output->outputError(" Problems unloading solution point " + std::to_string(i)
                                + " symbol " + std::to_string(k));
                            error = true;
                            break;
                        }
                    }
                }

                if(gmoFinalizeSolPoolMerge(modelingObject, handle))
                {
                    env->output->outputError(" Problems finalizing merged solution pool");
                    error = true;
                }

                if(!error)
                {
                    env->output->outputDebug("");
                    env->output->outputDebug(" Written " + std::to_string(r->primalSolutions.size() - 1)
                        + " alternate solutions to " + solfile);
                }
            }
            else
            {
                env->output->outputError(" Problems preparing merged solution pool\n");
            }
        }
    }
    else if(!solfile.empty() && r->primalSolutions.size() == 1)
    {
        env->output->outputInfo("");
        env->output->outputInfo(" Only one solution found, skip dumping alternate solutions.");
    }
}

void ModelingSystemGAMS::clearGAMSObjects()
{
    if(createdgmo && modelingObject != nullptr)
    {
        gmoFree(&modelingObject);
        modelingObject = nullptr;

        assert(modelingEnvironment != nullptr);
        gevFree(&modelingEnvironment);
        modelingEnvironment = nullptr;
    }

    if(auditLicensing != nullptr)
    {
        palFree(&auditLicensing);
        auditLicensing = nullptr;
    }

    /* remove temporary directory contents if not in debug mode (should have only files) and directory itself) */
    if(createdtmpdir && !env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        fs::filesystem::remove_all(tmpdirname);
        createdtmpdir = false;
    }
}

bool ModelingSystemGAMS::copyVariables(ProblemPtr destination)
{
    env->output->outputTrace(" Starting to copy variables between GAMS modeling and SHOT problem objects.");

    int numVariables = gmoN(modelingObject);

    if(numVariables > 0)
    {
        double minLBCont = env->settings->getSetting<double>("Model.Variables.Continuous.MinimumLowerBound");
        double maxUBCont = env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");
        double minLBInt = env->settings->getSetting<double>("Model.Variables.Integer.MinimumLowerBound");
        double maxUBInt = env->settings->getSetting<double>("Model.Variables.Integer.MaximumUpperBound");

        double* variableLBs = new double[numVariables];
        double* variableUBs = new double[numVariables];
        gmoGetVarLower(modelingObject, variableLBs);
        gmoGetVarUpper(modelingObject, variableUBs);

        for(int i = 0; i < numVariables; i++)
        {
            if(gmoDict(modelingObject))
                gmoGetVarNameOne(modelingObject, i, buffer);
            else
                snprintf(buffer, sizeof(buffer), "x%08d", i);

            std::string variableName = buffer;

            E_VariableType variableType;
            double semiBound = NAN;
            bool isSemi = false;

            // Whether a missing or too large integer bound is replaced with the limit from the settings
            bool hasArtificialLowerBound = false;
            bool hasArtificialUpperBound = false;

            switch(gmoGetVarTypeOne(modelingObject, i))
            {
            case gmovar_X:
            case gmovar_S1:
            case gmovar_S2:
                variableType = E_VariableType::Real;

                if(variableLBs[i] < minLBCont)
                {
                    variableLBs[i] = minLBCont;
                }

                if(variableUBs[i] > maxUBCont)
                {
                    variableUBs[i] = maxUBCont;
                }

                break;

            case gmovar_B:
                variableType = E_VariableType::Binary;

                if(variableLBs[i] < 0.0)
                {
                    variableLBs[i] = 0.0;
                }

                if(variableUBs[i] > 1.0)
                {
                    variableUBs[i] = 1.0;
                }

                break;

            case gmovar_I:
                variableType = E_VariableType::Integer;

                if(variableLBs[i] < minLBInt)
                {
                    variableLBs[i] = minLBInt;
                    hasArtificialLowerBound = true;
                }

                if(variableUBs[i] > maxUBInt)
                {
                    variableUBs[i] = maxUBInt;
                    hasArtificialUpperBound = true;
                }

                break;

            case gmovar_SC:
                variableType = E_VariableType::Semicontinuous;

                if(variableLBs[i] > 0.0)
                {
                    semiBound = variableLBs[i];
                    variableLBs[i] = 0.0;
                    isSemi = true;
                }
                else if(variableUBs[i] < 0.0)
                {
                    semiBound = variableUBs[i];
                    variableUBs[i] = 0.0;
                    isSemi = true;
                }
                else
                {
                    variableType = E_VariableType::Real;
                }

                if(variableLBs[i] < minLBCont)
                {
                    variableLBs[i] = minLBCont;
                }

                if(variableUBs[i] > maxUBCont)
                {
                    variableUBs[i] = maxUBCont;
                }

                break;
            case gmovar_SI:
                variableType = E_VariableType::Semiinteger;

                if(variableLBs[i] > 0.0)
                {
                    semiBound = variableLBs[i];
                    variableLBs[i] = 0.0;
                    isSemi = true;
                }
                else if(variableUBs[i] < 0.0)
                {
                    semiBound = variableUBs[i];
                    variableUBs[i] = 0.0;
                    isSemi = true;
                }
                else
                {
                    variableType = E_VariableType::Integer;
                }

                if(variableLBs[i] < minLBInt)
                {
                    variableLBs[i] = minLBInt;
                    hasArtificialLowerBound = true;
                }

                if(variableUBs[i] > maxUBInt)
                {
                    variableUBs[i] = maxUBInt;
                    hasArtificialUpperBound = true;
                }

                isSemi = true;

                break;
            default:
                env->output->outputError(" Unsupported variable type.");

                delete[] variableLBs;
                delete[] variableUBs;

                return (false);
                break;
            }

            if(isSemi)
            {
                auto variable = std::make_shared<SHOT::Variable>(
                    variableName, variableType, variableLBs[i], variableUBs[i], semiBound);
                variable->properties.hasArtificialLowerBound = hasArtificialLowerBound;
                variable->properties.hasArtificialUpperBound = hasArtificialUpperBound;
                destination->add(std::move(variable));
            }
            else
            {
                auto variable
                    = std::make_shared<SHOT::Variable>(variableName, variableType, variableLBs[i], variableUBs[i]);
                variable->properties.hasArtificialLowerBound = hasArtificialLowerBound;
                variable->properties.hasArtificialUpperBound = hasArtificialUpperBound;
                destination->add(std::move(variable));
            }
        }

        delete[] variableLBs;
        delete[] variableUBs;
    }
    else
    {
        env->output->outputError(" Problem has no variables.");

        return (false);
    }

    env->output->outputTrace(" Finished copying variables between GAMS modeling and SHOT problem objects.");

    return (true);
}

bool ModelingSystemGAMS::copyObjectiveFunction(ProblemPtr destination)
{
    env->output->outputTrace(" Starting to copy objective function between GAMS modeling and SHOT problem objects.");

    // A constrained nonlinear system (CNS) has no objective, and a feasible point is looked for by minimizing zero
    if(gmoModelType(modelingObject) == gmoProc_cns)
    {
        destination->add(std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize));

        env->output->outputTrace(
            " Problem is a constrained nonlinear system without an objective function, using a zero objective.");

        return (true);
    }

    ObjectiveFunctionPtr objectiveFunction;

    switch(gmoGetObjOrder(modelingObject))
    {
    case gmoorder_L:
        objectiveFunction = std::make_shared<LinearObjectiveFunction>();
        break;

    case gmoorder_Q:
        objectiveFunction = std::make_shared<QuadraticObjectiveFunction>();
        break;

    case gmoorder_NL:
        objectiveFunction = std::make_shared<NonlinearObjectiveFunction>();
        break;

    default:
        env->output->outputError(" Objective function of unknown type.");
        return (false);
        break;
    }

    if(gmoSense(modelingObject) == gmoObj_Min)
        objectiveFunction->direction = E_ObjectiveFunctionDirection::Minimize;
    else
        objectiveFunction->direction = E_ObjectiveFunctionDirection::Maximize;

    objectiveFunction->constant = gmoObjConst(modelingObject);

    // Now copying the linear terms (if any)
    if(gmoN(modelingObject) > 0)
    {
        int* variableIndexes = new int[gmoObjNZ(modelingObject)];
        double* coefficients = new double[gmoObjNZ(modelingObject)];
        int* nonlinearFlags = new int[gmoObjNZ(modelingObject)];
        int numberOfNonzeros;
        int numberOfNonlinearNonzeros;

        gmoGetObjSparse(modelingObject, variableIndexes, coefficients, nonlinearFlags, &numberOfNonzeros,
            &numberOfNonlinearNonzeros);

        int numberLinearTerms = numberOfNonzeros - numberOfNonlinearNonzeros;

        for(int i = 0; i < numberLinearTerms; ++i)
        {
            try
            {
                VariablePtr variable = destination->getVariable(variableIndexes[i]);

                if(variable->lowerBound == variable->upperBound)
                {
                    (std::static_pointer_cast<LinearObjectiveFunction>(objectiveFunction))->constant
                        += variable->lowerBound * coefficients[i];
                }
                else
                {
                    (std::static_pointer_cast<LinearObjectiveFunction>(objectiveFunction))
                        ->add(std::make_shared<LinearTerm>(coefficients[i], variable));
                }
            }
            catch(const VariableNotFoundException&)
            {
                delete[] variableIndexes;
                delete[] coefficients;
                delete[] nonlinearFlags;

                return (false);
            }
        }

        delete[] variableIndexes;
        delete[] coefficients;
        delete[] nonlinearFlags;
    }

    destination->add(objectiveFunction);

    env->output->outputTrace(" Finished copying objective function between GAMS modeling and SHOT problem objects.");

    return (true);
}

bool ModelingSystemGAMS::copyConstraints(ProblemPtr destination)
{
    env->output->outputTrace(" Starting to copy constraints between GAMS modeling and SHOT problem objects.");

    int numberOfConstraints = gmoM(modelingObject);

    if(numberOfConstraints > 0)
    {
        for(int i = 0; i < numberOfConstraints; i++)
        {
            double lb;
            double ub;

            switch(gmoGetEquTypeOne(modelingObject, i))
            {
            case gmoequ_E:
                lb = ub = gmoGetRhsOne(modelingObject, i);
                break;

            case gmoequ_L:
                lb = SHOT_DBL_MIN;
                ub = gmoGetRhsOne(modelingObject, i);
                break;

            case gmoequ_G:
                lb = gmoGetRhsOne(modelingObject, i);
                ub = SHOT_DBL_MAX;
                break;

            case gmoequ_N:
                lb = SHOT_DBL_MIN;
                ub = SHOT_DBL_MAX;
                break;

            default:
                env->output->outputError(" Constraint index" + std::to_string(i) + "is of unknown type.");
                return (false);
            }

            if(gmoDict(modelingObject))
                gmoGetEquNameOne(modelingObject, i, buffer);
            else
                snprintf(buffer, sizeof(buffer), "e%08d", i);

            switch(gmoGetEquOrderOne(modelingObject, i))
            {
            case(gmoorder_L):
            {
                LinearConstraintPtr constraint = std::make_shared<LinearConstraint>(buffer, lb, ub);
                destination->add(std::move(constraint));
                break;
            }
            case(gmoorder_Q):
            {
                if(rowHasNonfixedQuadraticTerms(destination, i))
                {
                    QuadraticConstraintPtr constraint = std::make_shared<QuadraticConstraint>(buffer, lb, ub);
                    destination->add(std::move(constraint));
                }
                else
                {
                    LinearConstraintPtr constraint = std::make_shared<LinearConstraint>(buffer, lb, ub);
                    destination->add(std::move(constraint));
                }

                break;
            }
            case(gmoorder_NL):
            {
                NonlinearConstraintPtr constraint = std::make_shared<NonlinearConstraint>(buffer, lb, ub);
                destination->add(std::move(constraint));
                break;
            }
            default:
                env->output->outputError(" Constraint index" + std::to_string(i) + "is of unknown type.");
                return (false);
            }
        }
    }
    else
    {
        env->output->outputDebug(" GAMS modeling object does not have any constraints.");
    }

    env->output->outputTrace(" Finished copying constraints between GAMS modeling and SHOT problem objects.");

    return (true);
}

// A quadratic term with a fixed variable is folded into a linear term or into the constant when the terms are
// copied, so it does not make the equation quadratic. Creating a quadratic constraint for such an equation would
// leave a linear constraint among the quadratic ones, counted in none of the constraint classes.
bool ModelingSystemGAMS::rowHasNonfixedQuadraticTerms(ProblemPtr destination, int rowIndex)
{
    int numQuadraticTerms = gmoGetRowQNZOne(modelingObject, rowIndex);

    if(numQuadraticTerms == 0)
        return (false);

    std::vector<int> variableOneIndexes(numQuadraticTerms);
    std::vector<int> variableTwoIndexes(numQuadraticTerms);
    std::vector<double> quadraticCoefficients(numQuadraticTerms);

#if GMOAPIVERSION <= 19
    gmoGetRowQ(
        modelingObject, rowIndex, variableOneIndexes.data(), variableTwoIndexes.data(), quadraticCoefficients.data());
#else
    gmoGetRowQMat(
        modelingObject, rowIndex, variableOneIndexes.data(), variableTwoIndexes.data(), quadraticCoefficients.data());
#endif

    for(int j = 0; j < numQuadraticTerms; ++j)
    {
        try
        {
            VariablePtr firstVariable = destination->getVariable(variableOneIndexes[j]);
            VariablePtr secondVariable = destination->getVariable(variableTwoIndexes[j]);

            if(firstVariable->lowerBound != firstVariable->upperBound
                && secondVariable->lowerBound != secondVariable->upperBound)
                return (true);
        }
        catch(const VariableNotFoundException&)
        {
            return (true);
        }
    }

    return (false);
}

bool ModelingSystemGAMS::copyLinearTerms(ProblemPtr destination)
{
    env->output->outputTrace(" Starting to copy linear terms between GAMS modeling and SHOT problem objects.");

    double* linearCoefficients = new double[gmoNZ(modelingObject) + gmoN(modelingObject)];
    int* variableIndexes = new int[gmoNZ(modelingObject) + gmoN(modelingObject)];
    int* nonlinearFlags = new int[gmoN(modelingObject)];

    int numConstraints = gmoM(modelingObject);
    int nz = 0;
    for(int row = 0; row < numConstraints; ++row)
    {
        int rownz;
        int nlnz;

        gmoGetRowSparse(
            modelingObject, row, &variableIndexes[nz], &linearCoefficients[nz], nonlinearFlags, &rownz, &nlnz);

        try
        {
            LinearConstraintPtr constraint
                = std::static_pointer_cast<LinearConstraint>(destination->getConstraint(row));

            // The terms are added all at once, since adding them one by one searches the terms of the constraint
            LinearTerms linearTerms;
            linearTerms.reserve(rownz);

            for(int j = 0; j < rownz; j++)
            {
                auto variable = destination->getVariable(variableIndexes[j]);

                if(variable->lowerBound == variable->upperBound)
                    constraint->constant += variable->lowerBound * linearCoefficients[j];
                else
                    linearTerms.push_back(std::make_shared<LinearTerm>(linearCoefficients[j], variable));
            }

            constraint->add(linearTerms);
        }
        catch(const VariableNotFoundException&)
        {
            delete[] linearCoefficients;
            delete[] variableIndexes;
            delete[] nonlinearFlags;
            return (false);
        }
        catch(const ConstraintNotFoundException&)
        {
            delete[] linearCoefficients;
            delete[] variableIndexes;
            delete[] nonlinearFlags;
            return (false);
        }
    }

    delete[] linearCoefficients;
    delete[] variableIndexes;
    delete[] nonlinearFlags;

    env->output->outputTrace(" Finished copying linear terms between GAMS modeling and SHOT problem objects.");

    return (true);
}

bool ModelingSystemGAMS::copyQuadraticTerms(ProblemPtr destination)
{
    env->output->outputTrace(" Starting to copy quadratic terms between GAMS modeling and SHOT problem objects.");

    if(gmoModelType(modelingObject) != gmoProc_cns && gmoGetObjOrder(modelingObject) == gmoorder_Q)
    {
#if GMOAPIVERSION <= 19
        int numQuadraticTerms = gmoObjQNZ(modelingObject);
#else
        int numQuadraticTerms = gmoObjQMatNZ(modelingObject);
#endif

        int* variableOneIndexes = new int[numQuadraticTerms];
        int* variableTwoIndexes = new int[numQuadraticTerms];
        double* quadraticCoefficients = new double[numQuadraticTerms];

#if GMOAPIVERSION <= 19
        gmoGetObjQ(modelingObject, variableOneIndexes, variableTwoIndexes, quadraticCoefficients);
#else
        gmoGetObjQMat(modelingObject, variableOneIndexes, variableTwoIndexes, quadraticCoefficients);
#endif

        for(int j = 0; j < numQuadraticTerms; ++j)
        {
            if(variableOneIndexes[j] == variableTwoIndexes[j])
                quadraticCoefficients[j] /= 2.0; /* for some strange reason, the coefficients on the diagonal are
                                                    multiplied by 2 in GMO */

            try
            {
                VariablePtr firstVariable = destination->getVariable(variableOneIndexes[j]);
                VariablePtr secondVariable = destination->getVariable(variableTwoIndexes[j]);

                bool firstVariableFixed = firstVariable->lowerBound == firstVariable->upperBound;
                bool secondVariableFixed = secondVariable->lowerBound == secondVariable->upperBound;

                if(firstVariableFixed && secondVariableFixed)
                {
                    destination->objectiveFunction->constant
                        += quadraticCoefficients[j] * firstVariable->lowerBound * secondVariable->lowerBound;
                }
                else if(firstVariableFixed)
                {
                    (std::static_pointer_cast<LinearObjectiveFunction>(destination->objectiveFunction))
                        ->add(std::make_shared<LinearTerm>(
                            quadraticCoefficients[j] * firstVariable->lowerBound, secondVariable));
                }
                else if(secondVariableFixed)
                {
                    (std::static_pointer_cast<LinearObjectiveFunction>(destination->objectiveFunction))
                        ->add(std::make_shared<LinearTerm>(
                            quadraticCoefficients[j] * secondVariable->lowerBound, firstVariable));
                }
                else
                {
                    (std::static_pointer_cast<QuadraticObjectiveFunction>(destination->objectiveFunction))
                        ->add(std::make_shared<QuadraticTerm>(quadraticCoefficients[j], firstVariable, secondVariable));
                }
            }
            catch(const VariableNotFoundException&)
            {
                delete[] variableOneIndexes;
                delete[] variableTwoIndexes;
                delete[] quadraticCoefficients;

                return (false);
            }
        }

        delete[] variableOneIndexes;
        delete[] variableTwoIndexes;
        delete[] quadraticCoefficients;
    }

    int numberOfConstraints = gmoM(modelingObject);

    for(int i = 0; i < numberOfConstraints; ++i)
    {
        if(gmoGetEquOrderOne(modelingObject, i) == gmoorder_Q)
        {
            // handle quadratic equation

            int numQuadraticTerms = gmoGetRowQNZOne(modelingObject, i);

            int* variableOneIndexes = new int[numQuadraticTerms];
            int* variableTwoIndexes = new int[numQuadraticTerms];
            double* quadraticCoefficients = new double[numQuadraticTerms];

#if GMOAPIVERSION <= 19
            gmoGetRowQ(modelingObject, i, variableOneIndexes, variableTwoIndexes, quadraticCoefficients);
#else
            gmoGetRowQMat(modelingObject, i, variableOneIndexes, variableTwoIndexes, quadraticCoefficients);
#endif

            // The linear terms of the fixed variables are collected and added at once, since
            // LinearConstraint::add(term) searches every term already in the constraint, which is quadratic in the
            // number of terms of a row of mostly fixed variables. The constraint is kept from the loop, where the
            // exception of a missing one is already handled
            std::vector<LinearTermPtr> collectedLinearTerms;
            LinearConstraintPtr linearConstraint;

            for(int j = 0; j < numQuadraticTerms; ++j)
            {
                if(variableOneIndexes[j] == variableTwoIndexes[j])
                    quadraticCoefficients[j] /= 2.0; /* for some strange reason, the coefficients on the diagonal
                                                        are multiplied by 2 in GMO */

                try
                {
                    VariablePtr firstVariable = destination->getVariable(variableOneIndexes[j]);
                    VariablePtr secondVariable = destination->getVariable(variableTwoIndexes[j]);

                    bool firstVariableFixed = firstVariable->lowerBound == firstVariable->upperBound;
                    bool secondVariableFixed = secondVariable->lowerBound == secondVariable->upperBound;

                    linearConstraint = std::static_pointer_cast<LinearConstraint>(destination->getConstraint(i));

                    if(firstVariableFixed && secondVariableFixed)
                    {
                        linearConstraint->constant
                            += quadraticCoefficients[j] * firstVariable->lowerBound * secondVariable->lowerBound;
                    }
                    else if(firstVariableFixed)
                    {
                        collectedLinearTerms.push_back(std::make_shared<LinearTerm>(
                            quadraticCoefficients[j] * firstVariable->lowerBound, secondVariable));
                    }
                    else if(secondVariableFixed)
                    {
                        collectedLinearTerms.push_back(std::make_shared<LinearTerm>(
                            quadraticCoefficients[j] * secondVariable->lowerBound, firstVariable));
                    }
                    else
                    {
                        (std::static_pointer_cast<QuadraticConstraint>(destination->getConstraint(i)))
                            ->add(std::make_shared<QuadraticTerm>(
                                quadraticCoefficients[j], firstVariable, secondVariable));
                    }
                }
                catch(const VariableNotFoundException&)
                {
                    delete[] variableOneIndexes;
                    delete[] variableTwoIndexes;
                    delete[] quadraticCoefficients;

                    return (false);
                }
                catch(const ConstraintNotFoundException&)
                {
                    delete[] variableOneIndexes;
                    delete[] variableTwoIndexes;
                    delete[] quadraticCoefficients;

                    return (false);
                }
            }

            if(collectedLinearTerms.size() > 0)
                linearConstraint->add(LinearTerms(std::move(collectedLinearTerms)));

            delete[] variableOneIndexes;
            delete[] variableTwoIndexes;
            delete[] quadraticCoefficients;
        }
    }

    env->output->outputTrace(" Finished copying quadratic terms between GAMS modeling and SHOT problem objects.");

    return (true);
}

bool ModelingSystemGAMS::copyNonlinearExpressions(ProblemPtr destination)
{
    env->output->outputTrace(" Starting to copy nonlinear expressions between GAMS modeling and SHOT problem objects.");

    int* opcodes = new int[gmoNLCodeSizeMaxRow(modelingObject) + 1];
    int* fields = new int[gmoNLCodeSizeMaxRow(modelingObject) + 1];
    int constantlen = gmoNLConst(modelingObject);
    double* constants = (double*)gmoPPool(modelingObject);
    int codelen;

    if(gmoModelType(modelingObject) != gmoProc_cns && gmoObjNLNZ(modelingObject) > 0
        && gmoGetObjOrder(modelingObject) == gmoorder_NL)
    {
        // handle nonlinear objective

        gmoDirtyGetObjFNLInstr(modelingObject, &codelen, opcodes, fields);

        try
        {
            auto destinationExpression
                = parseGamsInstructions(codelen, opcodes, fields, constantlen, constants, destination);

            if(codelen > 0)
            {
                double objjacval = gmoObjJacVal(modelingObject);
                if(objjacval == 1.0)
                {
                    // scale by -1/objjacval = negate
                    destinationExpression = std::make_shared<ExpressionNegate>(destinationExpression);
                }
                else if(objjacval != -1.0)
                {
                    // scale by -1/objjacval
                    destinationExpression = std::make_shared<ExpressionProduct>(
                        std::make_shared<ExpressionConstant>(-1 / objjacval), destinationExpression);
                }

                auto objective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(destination->objectiveFunction);
                objective->add(std::move(destinationExpression));
            }
        }
        catch(const ConstraintNotFoundException&)
        {
            delete[] opcodes;
            delete[] fields;
            delete[] constants;
            return (false);
        }
    }

    for(int i = 0; i < gmoM(modelingObject); ++i)
    {
        if(gmoGetEquOrderOne(modelingObject, i) == gmoorder_NL)
        {
            gmoDirtyGetRowFNLInstr(modelingObject, i, &codelen, opcodes, fields);
            if(codelen == 0)
                continue;

            try
            {
                auto destinationExpression
                    = parseGamsInstructions(codelen, opcodes, fields, constantlen, constants, destination);

                auto constraint = std::dynamic_pointer_cast<NonlinearConstraint>(destination->getConstraint(i));

                if(!constraint)
                {
                    env->output->outputError(
                        fmt::format(" Constraint {} has nonlinear terms but is not a NonlinearConstraint (order: {})",
                            i, gmoGetEquOrderOne(modelingObject, i)));
                    delete[] opcodes;
                    delete[] fields;
                    delete[] constants;
                    return (false);
                }

                constraint->add(std::move(destinationExpression));
            }
            catch(const ConstraintNotFoundException&)
            {
                delete[] opcodes;
                delete[] fields;
                delete[] constants;
                return (false);
            }
        }
    }

    delete[] opcodes;
    delete[] fields;

    env->output->outputTrace(" Finished copying nonlinear expressions between GAMS modeling and SHOT problem objects.");

    return (true);
}

bool ModelingSystemGAMS::copySOS(ProblemPtr destination)
{
    int numSos1;
    int numSos2;
    int nzSos;
    gmoGetSosCounts(modelingObject, &numSos1, &numSos2, &nzSos);
    if(nzSos == 0)
        return true;

    int numSos = numSos1 + numSos2;
    int* sostype = new int[numSos];
    int* sosbeg = new int[numSos + 1];
    int* sosind = new int[nzSos];
    double* soswt = new double[nzSos];

    (void)gmoGetSosConstraints(modelingObject, sostype, sosbeg, sosind, soswt);

    for(int i = 0; i < numSos; ++i)
    {
        Variables vars;
        vars.reserve(sosbeg[i + 1] - sosbeg[i]);

        VectorDouble weights;
        weights.reserve(sosbeg[i + 1] - sosbeg[i]);

        for(int j = sosbeg[i]; j < sosbeg[i + 1]; ++j)
        {
            assert(gmoGetVarTypeOne(modelingObject, sosind[j]) == (sostype[i] == 1 ? (int)gmovar_S1 : (int)gmovar_S2));
            vars.push_back(destination->getVariable(sosind[j]));
            weights.push_back(soswt[j]);
        }

        destination->add(
            std::make_shared<SpecialOrderedSet>((sostype[i] == 1) ? E_SOSType::One : E_SOSType::Two, vars, weights));
    }

    delete[] soswt;
    delete[] sosind;
    delete[] sosbeg;
    delete[] sostype;

    return true;
}

NonlinearExpressionPtr ModelingSystemGAMS::parseGamsInstructions(int codelen, /**< length of GAMS instructions */
    int* opcodes, /**< opcodes of GAMS instructions */
    int* fields, /**< fields of GAMS instructions */
    [[maybe_unused]] int constantlen, /**< length of GAMS constants pool */
    double* constants, /**< GAMS constants pool */
    const ProblemPtr& destination)
{
    bool debugoutput = gevGetIntOpt(modelingEnvironment, gevInteger1) & 0x4;
#define debugout                                                                                                       \
    if(debugoutput)                                                                                                    \
    std::clog

    std::vector<NonlinearExpressionPtr> stack;
    stack.reserve(20);

    // The number of arguments of the next call of a function with a variable number of arguments, e.g., poly
    int numberOfFunctionArguments = 0;

    for(int i = 0; i < codelen; ++i)
    {
        auto opcode = (GamsOpCode)opcodes[i];
        int address = fields[i] - 1;

        debugout << '\t' << GamsOpCodeName[opcode] << ": ";

        switch(opcode)
        {
        case nlNoOp: // no operation
        case nlStore: // store row
        case nlHeader: // header
        {
            // debugout << "ignored" << std::endl;
            break;
        }

        case nlPushV: // push variable
        {
            address = gmoGetjSolver(modelingObject, address);
            stack.push_back(std::make_shared<ExpressionVariable>(destination->getVariable(address)));
            break;
        }

        case nlPushI: // push constant
        {
            stack.push_back(std::make_shared<ExpressionConstant>(constants[address]));
            break;
        }

        case nlPushZero: // push zero
        {
            stack.push_back(std::make_shared<ExpressionConstant>(0.0));
            break;
        }

        case nlAdd: // add
        {
            bool child1IsSum = (stack.rbegin()[1]->getType() == E_NonlinearExpressionTypes::Sum);
            bool child0IsSum = (stack.rbegin()[0]->getType() == E_NonlinearExpressionTypes::Sum);

            if(child1IsSum && child0IsSum) // Add children of last element on stack to the previous element's children
            {
                std::static_pointer_cast<ExpressionSum>(stack.rbegin()[1])
                    ->children.add(std::move(std::static_pointer_cast<ExpressionSum>(stack.rbegin()[0])->children));
                stack.pop_back();
            }
            else if(child1IsSum) // Add last element on stack to the previous element's children
            {
                std::static_pointer_cast<ExpressionSum>(stack.rbegin()[1])->children.add(std::move(stack.rbegin()[0]));
                stack.pop_back();
            }
            else if(child0IsSum) // Add the element before the last element on stack to the last element's children,
                                 // remove the last two from stack and readd the correct one
            {
                auto tmpElement = stack.rbegin()[0];
                std::static_pointer_cast<ExpressionSum>(tmpElement)->children.add(std::move(stack.rbegin()[1]));
                stack.pop_back();
                stack.pop_back();
                stack.push_back(tmpElement);
            }
            else // Create a new sum and add the two last elements on the stack to this
            {
                auto sum = std::make_shared<ExpressionSum>();
                sum->children.add(std::move(stack.rbegin()[1]));
                sum->children.add(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.pop_back();
                stack.push_back(std::move(sum));
            }

            break;
        }

        case nlAddV: // add variable
        {
            address = gmoGetjSolver(modelingObject, address);

            auto variable = destination->getVariable(address);

            bool mainIsSum = (stack.rbegin()[0]->getType() == E_NonlinearExpressionTypes::Sum);

            if(variable->lowerBound == variable->upperBound)
            {
                if(mainIsSum)
                {
                    std::static_pointer_cast<ExpressionSum>(stack.rbegin()[0])
                        ->children.add(std::make_shared<ExpressionConstant>(variable->lowerBound));
                }
                else
                {
                    auto expression = std::make_shared<ExpressionSum>(
                        std::make_shared<ExpressionConstant>(variable->lowerBound), std::move(stack.rbegin()[0]));
                    stack.pop_back();
                    stack.push_back(std::move(expression));
                }
            }
            else
            {
                if(mainIsSum)
                {
                    std::static_pointer_cast<ExpressionSum>(stack.rbegin()[0])
                        ->children.add(std::make_shared<ExpressionVariable>(variable));
                }
                else
                {
                    auto expression = std::make_shared<ExpressionSum>(
                        std::make_shared<ExpressionVariable>(variable), std::move(stack.rbegin()[0]));
                    stack.pop_back();
                    stack.push_back(std::move(expression));
                }
            }

            break;
        }

        case nlAddI: // add immediate
        {
            auto expression = std::make_shared<ExpressionSum>(
                std::make_shared<ExpressionConstant>(constants[address]), stack.rbegin()[0]);
            stack.pop_back();
            stack.push_back(std::move(expression));
            break;
        }

        case nlSub: // minus
        {
            bool mainIsSum = (stack.rbegin()[1]->getType() == E_NonlinearExpressionTypes::Sum);

            if(mainIsSum)
            {
                std::static_pointer_cast<ExpressionSum>(stack.rbegin()[1])
                    ->children.add(std::make_shared<ExpressionNegate>(std::move(stack.rbegin()[0])));
                stack.pop_back();
            }
            else
            {
                auto expression = std::make_shared<ExpressionSum>(
                    std::move(stack.rbegin()[1]), std::make_shared<ExpressionNegate>(std::move(stack.rbegin()[0])));
                stack.pop_back();
                stack.pop_back();
                stack.push_back(expression);
            }

            break;
        }

        case nlSubV: // subtract variable
        {
            address = gmoGetjSolver(modelingObject, address);

            auto variable = destination->getVariable(address);

            if(variable->lowerBound == variable->upperBound)
            {
                auto expression = std::make_shared<ExpressionSum>(
                    std::move(stack.rbegin()[0]), std::make_shared<ExpressionConstant>(-variable->lowerBound));
                stack.pop_back();
                stack.push_back(expression);
            }
            else
            {
                auto expression = std::make_shared<ExpressionSum>(std::move(stack.rbegin()[0]),
                    std::make_shared<ExpressionNegate>(std::make_shared<ExpressionVariable>(variable)));
                stack.pop_back();
                stack.push_back(expression);
            }

            break;
        }

        case nlSubI: // subtract immediate
        {
            auto expression = std::make_shared<ExpressionSum>(std::move(stack.rbegin()[0]),
                std::make_shared<ExpressionNegate>(std::make_shared<ExpressionConstant>(constants[address])));
            stack.pop_back();
            stack.push_back(expression);
            break;
        }

        case nlMul: // multiply
        {
            bool child1IsProd = (stack.rbegin()[1]->getType() == E_NonlinearExpressionTypes::Product);
            bool child0IsProd = (stack.rbegin()[0]->getType() == E_NonlinearExpressionTypes::Product);

            if(child1IsProd && child0IsProd) // Add children of last element on stack to the previous element's children
            {
                std::static_pointer_cast<ExpressionProduct>(stack.rbegin()[1])
                    ->children.add(std::move(std::static_pointer_cast<ExpressionProduct>(stack.rbegin()[0])->children));
                stack.pop_back();
            }
            else if(child1IsProd) // Add last element on stack to the previous element's children
            {
                std::static_pointer_cast<ExpressionProduct>(stack.rbegin()[1])
                    ->children.add(std::move(stack.rbegin()[0]));
                stack.pop_back();
            }
            else if(child0IsProd) // Add the element before the last element on stack to the last element's children,
                                  // remove the last two from stack and readd the correct one
            {
                auto tmpElement = stack.rbegin()[0];
                std::static_pointer_cast<ExpressionProduct>(tmpElement)->children.add(std::move(stack.rbegin()[1]));
                stack.pop_back();
                stack.pop_back();
                stack.push_back(tmpElement);
            }
            else // Create a new product and add the two last elements on the stack to this
            {
                auto prod = std::make_shared<ExpressionProduct>();
                prod->children.add(std::move(stack.rbegin()[1]));
                prod->children.add(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.pop_back();
                stack.push_back(std::move(prod));
            }

            break;
        }

        case nlMulV: // multiply variable
        {
            address = gmoGetjSolver(modelingObject, address);

            auto variable = destination->getVariable(address);

            bool mainIsProd = (stack.rbegin()[0]->getType() == E_NonlinearExpressionTypes::Product);

            if(variable->lowerBound == variable->upperBound)
            {
                if(mainIsProd)
                {
                    std::static_pointer_cast<ExpressionProduct>(stack.rbegin()[0])
                        ->children.add(std::make_shared<ExpressionConstant>(variable->lowerBound));
                }
                else
                {
                    auto expression = std::make_shared<ExpressionProduct>(
                        std::make_shared<ExpressionConstant>(variable->lowerBound), std::move(stack.rbegin()[0]));
                    stack.pop_back();
                    stack.push_back(std::move(expression));
                }
            }
            else
            {
                if(mainIsProd)
                {
                    std::static_pointer_cast<ExpressionProduct>(stack.rbegin()[0])
                        ->children.add(std::make_shared<ExpressionVariable>(variable));
                }
                else
                {
                    auto expression = std::make_shared<ExpressionProduct>(
                        std::make_shared<ExpressionVariable>(variable), std::move(stack.rbegin()[0]));
                    stack.pop_back();
                    stack.push_back(std::move(expression));
                }
            }

            break;
        }

        case nlMulI: // multiply immediate
        {
            bool mainIsProd = (stack.rbegin()[0]->getType() == E_NonlinearExpressionTypes::Product);

            if(mainIsProd)
            {
                std::static_pointer_cast<ExpressionProduct>(stack.rbegin()[0])
                    ->children.add(std::make_shared<ExpressionConstant>(constants[address]));
            }
            else
            {
                auto expression = std::make_shared<ExpressionProduct>(
                    std::make_shared<ExpressionConstant>(constants[address]), std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(expression);
            }

            break;
        }

        case nlMulIAdd: // multiply immediate and add
        {
            auto expressionProduct = std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionConstant>(constants[address]), std::move(stack.rbegin()[0]));
            stack.pop_back();
            stack.push_back(std::move(expressionProduct));

            bool prevIsSum = (stack.rbegin()[1]->getType() == E_NonlinearExpressionTypes::Sum);

            if(prevIsSum)
            {
                std::static_pointer_cast<ExpressionSum>(stack.rbegin()[1])->children.add(std::move(stack.rbegin()[0]));
                stack.pop_back();
            }
            else
            {
                auto expressionSum
                    = std::make_shared<ExpressionSum>(std::move(stack.rbegin()[1]), std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.pop_back();
                stack.push_back(std::move(expressionSum));
            }

            break;
        }

        case nlDiv: // divide
        {
            auto expression
                = std::make_shared<ExpressionDivide>(std::move(stack.rbegin()[1]), std::move(stack.rbegin()[0]));
            stack.pop_back();
            stack.pop_back();
            stack.push_back(std::move(expression));
            break;
        }

        case nlDivV: // divide variable
        {
            address = gmoGetjSolver(modelingObject, address);

            auto variable = destination->getVariable(address);

            if(variable->lowerBound == variable->upperBound)
            {
                auto expression = std::make_shared<ExpressionDivide>(
                    std::move(stack.rbegin()[0]), std::make_shared<ExpressionConstant>(variable->lowerBound));
                stack.pop_back();
                stack.push_back(std::move(expression));
            }
            else
            {
                auto expression = std::make_shared<ExpressionDivide>(std::move(stack.rbegin()[0]),
                    std::make_shared<ExpressionVariable>(destination->getVariable(address)));
                stack.pop_back();
                stack.push_back(std::move(expression));
            }

            break;
        }

        case nlDivI: // divide immediate
        {
            auto expression = std::make_shared<ExpressionDivide>(
                std::move(stack.rbegin()[0]), std::make_shared<ExpressionConstant>(constants[address]));
            stack.pop_back();
            stack.push_back(std::move(expression));
            break;
        }

        case nlUMin: // unary minus
        {
            auto expression = std::make_shared<ExpressionNegate>(std::move(stack.rbegin()[0]));
            stack.pop_back();
            stack.push_back(std::move(expression));
            break;
        }

        case nlUMinV: // unary minus variable
        {
            address = gmoGetjSolver(modelingObject, address);

            auto variable = destination->getVariable(address);

            if(variable->lowerBound == variable->upperBound)
            {
                stack.push_back(std::make_shared<ExpressionConstant>(-variable->lowerBound));
            }
            else
            {
                stack.push_back(std::make_shared<ExpressionNegate>(
                    std::make_shared<ExpressionVariable>(destination->getVariable(address))));
            }

            break;
        }

        case nlFuncArgN: // number of function arguments
        {
            numberOfFunctionArguments = address + 1;
            break;
        }

        case nlCallArg1:
        case nlCallArg2:
        case nlCallArgN:
        {
            debugout << "call function ";

            switch(GamsFuncCode(address + 1))
            // undo shift by 1
            {

            case fnsqr:
            {
                auto expression = std::make_shared<ExpressionSquare>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fnarcsin:
            {
                auto expression = std::make_shared<ExpressionArcSin>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fnarccos:
            {
                auto expression = std::make_shared<ExpressionArcCos>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fnarctan:
            {
                auto expression = std::make_shared<ExpressionArcTan>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fnsinh:
            {
                auto expression = std::make_shared<ExpressionSinh>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fncosh:
            {
                auto expression = std::make_shared<ExpressionCosh>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fntanh:
            {
                auto expression = std::make_shared<ExpressionTanh>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fnsigmoid: // 1/(1 + exp(-x))
            {
                auto expression = std::make_shared<ExpressionDivide>(std::make_shared<ExpressionConstant>(1.0),
                    std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(1.0),
                        std::make_shared<ExpressionExp>(
                            std::make_shared<ExpressionNegate>(std::move(stack.rbegin()[0])))));
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fnentropy:
            {
                // -x*ln(x), which GAMS defines as zero for x = 0. The term 1e-20 is the one GAMS adds in centropy;
                // it keeps the value and the derivative finite in zero and changes the value by at most 1e-20. The
                // argument is used twice, as the same node, which Problem::finalize() copies.
                auto x = std::move(stack.rbegin()[0]);
                auto expression = std::make_shared<ExpressionNegate>(std::make_shared<ExpressionProduct>(x,
                    std::make_shared<ExpressionLog>(
                        std::make_shared<ExpressionSum>(x, std::make_shared<ExpressionConstant>(1e-20)))));
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fncentropy:
            {
                // x*ln((x + Z)/(y + Z)), where the constant Z is the optional third argument, by default 1e-20
                int numberOfArguments = (opcode == nlCallArgN) ? numberOfFunctionArguments : 2;

                if(numberOfArguments < 2 || numberOfArguments > 3)
                    throw OperationNotImplementedException(
                        "Error: The GAMS function centropy needs two or three arguments");

                double z = 1e-20;

                if(numberOfArguments == 3)
                {
                    if(stack.rbegin()[0]->getType() != E_NonlinearExpressionTypes::Constant)
                        throw OperationNotImplementedException(
                            "Error: The third argument of the GAMS function centropy must be a constant");

                    z = std::static_pointer_cast<ExpressionConstant>(stack.rbegin()[0])->constant;
                    stack.pop_back();
                }

                auto x = std::move(stack.rbegin()[1]);
                auto y = std::move(stack.rbegin()[0]);

                auto expression = std::make_shared<ExpressionProduct>(x,
                    std::make_shared<ExpressionLog>(std::make_shared<ExpressionDivide>(
                        std::make_shared<ExpressionSum>(x, std::make_shared<ExpressionConstant>(z)),
                        std::make_shared<ExpressionSum>(y, std::make_shared<ExpressionConstant>(z)))));
                stack.pop_back();
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fnarctan2:
            {
                auto expression = createArcTan2(std::move(stack.rbegin()[1]), std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fnedist: // sqrt(x1^2 + x2^2 + ...)
            {
                int numberOfArguments
                    = (opcode == nlCallArg1) ? 1 : ((opcode == nlCallArg2) ? 2 : numberOfFunctionArguments);

                if(numberOfArguments < 1 || (size_t)numberOfArguments > stack.size())
                    throw OperationNotImplementedException(
                        "Error: Wrong number of arguments for the GAMS function edist");

                NonlinearExpressions squares;

                for(int k = numberOfArguments - 1; k >= 0; k--)
                    squares.push_back(std::make_shared<ExpressionSquare>(stack.rbegin()[k]));

                stack.resize(stack.size() - numberOfArguments);
                stack.push_back(std::make_shared<ExpressionSquareRoot>(std::make_shared<ExpressionSum>(squares)));
                break;
            }

            case fnpoly:
            {
                // poly(x, a0, a1, ..., an) = a0 + a1*x + ... + an*x^n with constant coefficients
                int numberOfArguments
                    = (opcode == nlCallArg1) ? 1 : ((opcode == nlCallArg2) ? 2 : numberOfFunctionArguments);

                if(numberOfArguments < 2 || (size_t)numberOfArguments > stack.size())
                    throw OperationNotImplementedException(
                        "Error: Wrong number of arguments for the GAMS function poly");

                auto x = stack.rbegin()[numberOfArguments - 1];
                NonlinearExpressions terms;

                for(int k = 1; k < numberOfArguments; k++)
                {
                    auto coefficientExpression = stack.rbegin()[numberOfArguments - 1 - k];

                    if(coefficientExpression->getType() != E_NonlinearExpressionTypes::Constant)
                        throw OperationNotImplementedException(
                            "Error: The coefficients of the GAMS function poly must be constants");

                    double coefficient = std::static_pointer_cast<ExpressionConstant>(coefficientExpression)->constant;

                    if(coefficient == 0.0)
                        continue;

                    if(k == 1)
                        terms.push_back(std::make_shared<ExpressionConstant>(coefficient));
                    else if(k == 2)
                        terms.push_back(
                            std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(coefficient), x));
                    else
                        terms.push_back(
                            std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(coefficient),
                                std::make_shared<ExpressionPower>(
                                    x, std::make_shared<ExpressionConstant>((double)(k - 1)))));
                }

                stack.resize(stack.size() - numberOfArguments);

                if(terms.size() == 0)
                    stack.push_back(std::make_shared<ExpressionConstant>(0.0));
                else if(terms.size() == 1)
                    stack.push_back(terms[0]);
                else
                    stack.push_back(std::make_shared<ExpressionSum>(terms));

                break;
            }

            case fnexp:
            {
                auto expression = std::make_shared<ExpressionExp>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fnlog:
            {
                auto expression = std::make_shared<ExpressionLog>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(std::move(expression));
                break;
            }

            case fnlog10:
            {
                auto expression
                    = std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(1.0 / log(10.0)),
                        std::make_shared<ExpressionLog>(std::move(stack.rbegin()[0])));

                stack.pop_back();
                stack.push_back(expression);
                break;
            }

            case fnlog2:
            {
                auto expression
                    = std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(1.0 / log(2.0)),
                        std::make_shared<ExpressionLog>(std::move(stack.rbegin()[0])));
                stack.pop_back();
                stack.push_back(expression);
                break;
            }

            case fnsqrt:
            {
                auto expression = std::make_shared<ExpressionSquareRoot>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(expression);
                break;
            }

            case fnabs:
            {
                auto expression = std::make_shared<ExpressionAbs>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(expression);
                break;
            }

            case fnerrf:
            {
                auto expression = std::make_shared<ExpressionErrorFunction>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(expression);
                break;
            }

            case fnsignpower: // sign(x) * abs(x)^c
            {
                if(stack.rbegin()[0]->getType() != E_NonlinearExpressionTypes::Constant)
                    throw OperationNotImplementedException(
                        "Error: The GAMS function signpower is only supported with a constant exponent");

                double exponent = std::static_pointer_cast<ExpressionConstant>(stack.rbegin()[0])->constant;

                if(!(exponent > 0.0))
                    throw OperationNotImplementedException(
                        "Error: The GAMS function signpower is only supported with a positive exponent");

                auto expression = std::make_shared<ExpressionSignPower>(std::move(stack.rbegin()[1]), exponent);
                stack.pop_back();
                stack.pop_back();
                stack.push_back(expression);
                break;
            }

            case fncos:
            {
                auto expression = std::make_shared<ExpressionCos>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(expression);
                break;
            }

            case fnsin:
            {
                auto expression = std::make_shared<ExpressionSin>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(expression);
                break;
            }

            case fntan:
            {
                auto expression = std::make_shared<ExpressionTan>(std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.push_back(expression);
                break;
            }

            case fnpower:
            case fnrpower: // x ^ y
            case fncvpower: // constant ^ x
            case fnvcpower: // x ^ constant
            {
                auto expression
                    = std::make_shared<ExpressionPower>(std::move(stack.rbegin()[1]), std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.pop_back();
                stack.push_back(expression);
                break;
            }

            case fnpi:
            {
                stack.push_back(std::make_shared<ExpressionConstant>(3.14159265));
                break;
            }

            case fndiv:
            {
                auto expression
                    = std::make_shared<ExpressionDivide>(std::move(stack.rbegin()[1]), std::move(stack.rbegin()[0]));
                stack.pop_back();
                stack.pop_back();
                stack.push_back(expression);
                break;
            }

            case fnmin:
            case fnmax:
            {
                int numberOfArguments
                    = (opcode == nlCallArg1) ? 1 : ((opcode == nlCallArg2) ? 2 : numberOfFunctionArguments);

                if(numberOfArguments < 1 || (size_t)numberOfArguments > stack.size())
                    throw OperationNotImplementedException(
                        "Error: Wrong number of arguments for the GAMS function min or max");

                NonlinearExpressions arguments;

                for(int k = numberOfArguments - 1; k >= 0; k--)
                    arguments.push_back(stack.rbegin()[k]);

                stack.resize(stack.size() - numberOfArguments);
                stack.push_back(
                    (GamsFuncCode(address + 1) == fnmax) ? createMaximum(arguments) : createMinimum(arguments));
                break;
            }

            // TODO some more we could handle
            case fnceil:
            case fnfloor:
            case fnround:
            case fnmod:
            case fntrunc:
            case fnsign:
            case fndunfm:
            case fndnorm:
            case fnerror:
            case fnfrac:
            case fnerrorl:
            case fnfact /* factorial */:
            case fnunfmi /* uniform random number */:
            case fnncpf /* fischer: sqrt(x1^2+x2^2+2*x3) */:
            case fnncpcm /* chen-mangasarian: x1-x3*ln(1+exp((x1-x2)/x3))*/:
            case fnboolnot:
            case fnbooland:
            case fnboolor:
            case fnboolxor:
            case fnboolimp:
            case fnbooleqv:
            case fnrelopeq:
            case fnrelopgt:
            case fnrelopge:
            case fnreloplt:
            case fnrelople:
            case fnrelopne:
            case fnifthen:
            case fngamma:
            case fnloggamma:
            case fnbeta:
            case fnlogbeta:
            case fngammareg:
            case fnbetareg:
            case fnncpvusin /* veelken-ulbrich */:
            case fnncpvupow /* veelken-ulbrich */:
            case fnbinomial:
            {
                debugout << "nr. " << address + 1 << " - unsupported. Error." << std::endl;
                char messageBuffer[256];
                snprintf(messageBuffer, sizeof(messageBuffer), "Error: Unsupported GAMS function %s.\n",
                    GamsFuncCodeName[address + 1]);
                gevLogStatPChar(modelingEnvironment, messageBuffer);
                throw OperationNotImplementedException(
                    fmt::format("Error: Unsupported GAMS function {}", GamsFuncCodeName[address + 1]));
            }
            default:
            {
                debugout << "nr. " << address + 1 << " - unsupported. Error." << std::endl;
                char messageBuffer[256];
                snprintf(
                    messageBuffer, sizeof(messageBuffer), "Error: Unsupported new GAMS function %d.\n", address + 1);
                gevLogStatPChar(modelingEnvironment, messageBuffer);
                throw OperationNotImplementedException(fmt::format("Error: Unsupported new GAMS function {}", address));
            }
            }
            break;
        }

        default:
        {
            debugout << "opcode " << opcode << " - unsuppored. Error." << std::endl;
            char messageBuffer[256];
            snprintf(
                messageBuffer, sizeof(messageBuffer), "Error: Unsupported GAMS opcode %s.\n", GamsOpCodeName[opcode]);
            gevLogStatPChar(modelingEnvironment, messageBuffer);
            throw OperationNotImplementedException(fmt::format("Error: Unsupported GAMS opcode {}", messageBuffer));
        }
        }
    }

    assert(stack.size() == 1);
    return stack[0];
#undef debugout
}

} // Namespace SHOT

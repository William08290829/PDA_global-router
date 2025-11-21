#include "Structure/Structure.hpp"
#include "Parser/ArgumentParser.hpp"
#include "Parser/Parser.hpp"
#include "Router/Router.hpp"
#include "Timer/Timer.hpp"
#include "OutputWriter/OutputWriter.hpp"
#include <iostream>
#include <random>
using namespace std;

int main(int argc, char *argv[]) {
    Timer timer;
    timer.startTotalTimer();
    ArgumentParser argParser;
    if (!argParser.argparse(argc, argv)) {
        return 1;
    }
    
    cout << "Input File: " << argParser.inputFile << "\n";
    cout << "Output File: " << argParser.outputFile << "\n";

    Graph graph;

    timer.startTimer("Parsing");
    if (!Parser::parse(argParser.inputFile, graph)) {
        cerr << "[Main] Parsing failed.\n";
        return 1;
    }
    cout << "[Main] Parsing succeeded.\n";
    timer.stopTimer("Parsing");

    // Routing
    timer.startTimer("Routing");
    Router router(graph);
    router.run(graph);
    timer.stopTimer("Routing");

    // Output
    timer.startTimer("Output Writing");
    OutputWriter(argParser.outputFile, graph);
    timer.stopTimer("Output Writing");

    timer.stopTotalTimer();
    timer.printAllTimers();

    
    return 0;
} 
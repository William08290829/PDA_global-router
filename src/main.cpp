#include "Structure/Structure.hpp"
#include "Parser/ArgumentParser.hpp"
#include "Parser/Parser.hpp"
#include "Router/Router.hpp"
#include "Timer/Timer.hpp"
#include "OutputWriter/OutputWriter.hpp"
#include <iostream>
#include <random>
using namespace std;

void debug (Graph& graph) {
    std::cout << "Graph dimensions: " << graph.width << " x " << graph.height << "\n";
    std::cout << "Number of nets: " << graph.nets.size() << "\n";
    // print net1
    std::cout << "First net name: " << (graph.nets.empty() ? "N/A" : graph.nets[0].name) << "\n";
    std::cout << "First net pins: ";
    if (!graph.nets.empty()) {
        for (const auto& pin : graph.nets[0].pins) {
            std::cout << "(" << pin.x << ", " << pin.y << ") ";
        }
        std::cout << "\n";
    } else {
        std::cout << "N/A\n";
    }
}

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
    
    debug(graph);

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
    // // print one path
    // if (!graph.nets.empty() && !graph.nets[0].path.empty()) {
    //     std::cout << "First net path: ";
    //     for (const auto& point : graph.nets[0].path) {
    //         std::cout << "(" << point.x << ", " << point.y << ") ";
    //     }
    //     std::cout << "\n";
    // } else {
    //     std::cout << "First net path: N/A\n";
    // }
    return 0;
} 
#ifndef LINKED_LIST_H
#define LINKED_LIST_H


#include <stdio.h>
#include "motion.h"

// Structure for a node
struct Node {
    MovBuf data;
    struct Node* next;
};

// Structure for the linked list
struct LinkedList {
    struct Node* head;
    int nodeCount;
};

// Macro to limit the number of nodes that can be created
#define MAX_NODES 50


// Function prototypes

// Function to create a new node
struct Node* createNode(MovBuf data);

// Function to add a node at the end of the linked list
bool addNode(struct LinkedList* list, MovBuf data);

// Function to remove a node from the linked list by its data
void removeNode(struct LinkedList* list, MovBuf data);

// Function to remove the node at the given index in the linked list
void removeNodeAtIndex(struct LinkedList* list, int index);

// Function to search for a node in the linked list
void searchNode(struct LinkedList* list, MovBuf data);

// Function to get the element at the required index
struct Data getElementAtIndex(struct LinkedList* list, int index);

// Function to print the linked list
void printList(struct LinkedList* list);

#endif /* LINKED_LIST_H */

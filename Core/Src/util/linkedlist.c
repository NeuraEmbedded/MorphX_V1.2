#include <stdio.h>
#include "FreeRTOS.h"
#include "stdbool.h"
#include "main.h"
#include "linkedlist.h"


// Function to create a new node
struct Node* createNode(MovBuf data) {
    struct Node* newNode = (struct Node*)pvPortMalloc(sizeof(struct Node));
    if (newNode == NULL) {
        printf("Memory allocation failed!\n");
        return NULL;
    }

    newNode->data = data;
    newNode->next = NULL;
    return newNode;
}

// Function to add a node at the end of the linked list
bool addNode(struct LinkedList* list, MovBuf data) {
    if (list->nodeCount >= MAX_NODES) {
        printf("Maximum number of nodes reached!\n");
        return false;
    }

    struct Node* newNode = createNode(data);
    if (newNode == NULL) {
        return false;
    }

    if (list->head == NULL) {
        list->head = newNode;
    } else {
        struct Node* current = list->head;
        while (current->next != NULL) {
            current = current->next;
        }
        current->next = newNode;
    }

    list->nodeCount++;
    printf("Node added to the list.\n");
    return true;
}

// Function to remove a node from the linked list by its data
void removeNode(struct LinkedList* list, MovBuf data) {
    if (list->head == NULL) {
        printf("List is empty!\n");
        return;
    }

    struct Node* current = list->head;
    struct Node* prev = NULL;

    // If the node to be deleted is the head node
    if (memcmp(&(current->data), &data, sizeof(MovBuf)) == 0) {
        list->head = current->next;
        vPortFree(current);
        list->nodeCount--;
        printf("Node removed from the list.\n");
        return;
    }

    // Find the node to be deleted
    while (current != NULL && memcmp(&(current->data), &data, sizeof(MovBuf)) != 0) {
        prev = current;
        current = current->next;
    }

    // If the node was not found
    if (current == NULL) {
        printf("Node not found in the list.\n");
        return;
    }

    // Unlink the node from the linked list
    prev->next = current->next;
    vPortFree(current);
    list->nodeCount--;
    printf("Node removed from the list.\n");
}

// Function to remove the node at the given index in the linked list
void removeNodeAtIndex(struct LinkedList* list, int index) {
    if (list->head == NULL) {
        printf("List is empty!\n");
        return;
    }

    if (index >= list->nodeCount) {
        printf("Index out of bounds!\n");
        return;
    }

    struct Node* current = list->head;
    struct Node* prev = NULL;
    int currentIndex = 0;

    // If the node to be deleted is the head node
    if (index == 0) {
        list->head = current->next;
        vPortFree(current);
        list->nodeCount--;
        printf("Node at index %d removed from the list.\n", index);
        return;
    }

    // Find the node to be deleted
    while (current != NULL && currentIndex < index) {
        prev = current;
        current = current->next;
        currentIndex++;
    }

    // If the node was not found
    if (current == NULL) {
        printf("Index out of bounds!\n");
        return;
    }

    // Unlink the node from the linked list
    prev->next = current->next;
    vPortFree(current);
    list->nodeCount--;
    printf("Node at index %d removed from the list.\n", index);
}

// Function to search for a node in the linked list
void searchNode(struct LinkedList* list, MovBuf data) {
    if (list->head == NULL) {
        printf("List is empty!\n");
        return;
    }

    struct Node* current = list->head;
    int index = 0;
    while (current != NULL && memcmp(&(current->data), &data, sizeof(MovBuf)) != 0) {
        current = current->next;
        index++;
    }

    if (current == NULL) {
        printf("Node not found in the list.\n");
    } else {
        printf("Node found at index %d.\n", index);
    }
}

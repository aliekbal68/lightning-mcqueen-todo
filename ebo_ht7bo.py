import json
import os

DATA_FILE = "mcqueen_tasks.json"


def load_tasks():
    if os.path.exists(DATA_FILE):
        try:
            with open(DATA_FILE, "r") as file:
                return json.load(file)
        except json.JSONDecodeError:
            print("Hmm, the save file looks broken. Starting with an empty list.")
            return []
    return []


def save_tasks(tasks):
    with open(DATA_FILE, "w") as file:
        json.dump(tasks, file, indent=4)


def print_menu():
    print("\n----------------------------------------")
    print("LIGHTNING MCQUEEN'S TO-DO LIST")
    print("1. Add a task")
    print("2. View my to-do list")
    print("3. Mark a task as done")
    print("4. Remove a task")
    print("5. Quit")
    print("----------------------------------------")


def add_task(tasks):
    task_name = input("Enter task description: ").strip()
    if task_name == "":
        print("Can't add a blank task, try again.")
        return
    tasks.append({"title": task_name, "done": False})
    save_tasks(tasks)
    print(f"Added '{task_name}' to your list.")


def view_tasks(tasks):
    print("\nCurrent To-Do List:")
    if len(tasks) == 0:
        print("Nothing on the list right now.")
        return
    count = 1
    for task in tasks:
        if task["done"] == True:
            status = "[Done]"
        else:
            status = "[Pending]"
        print(str(count) + ". " + task["title"] + " " + status)
        count += 1


def mark_done(tasks):
    if not tasks:
        print("No tasks to mark as done.")
        return
    view_tasks(tasks)
    choice = input("\nEnter the task number you finished: ")
    if choice.isdigit() == False:
        print("That's not a number.")
        return
    choice = int(choice)
    if choice < 1 or choice > len(tasks):
        print("That task number doesn't exist.")
        return
    tasks[choice - 1]["done"] = True
    save_tasks(tasks)
    print("Marked '" + tasks[choice - 1]["title"] + "' as done.")


def remove_task(tasks):
    if not tasks:
        print("No tasks to remove.")
        return
    view_tasks(tasks)
    choice = input("\nEnter the task number to remove: ")
    if choice.isdigit() == False:
        print("That's not a number.")
        return
    choice = int(choice)
    if choice < 1 or choice > len(tasks):
        print("That task number doesn't exist.")
        return
    removed = tasks.pop(choice - 1)
    save_tasks(tasks)
    print("Removed '" + removed["title"] + "' from the list.")


def main():
    tasks = load_tasks()
    print("Welcome back Lightning, let's see what's on the list today.")

    while True:
        print_menu()
        user_choice = input("Pick an option: ").strip()

        if user_choice == "1":
            add_task(tasks)
        elif user_choice == "2":
            view_tasks(tasks)
        elif user_choice == "3":
            mark_done(tasks)
        elif user_choice == "4":
            remove_task(tasks)
        elif user_choice == "5":
            print("Alright, catch ya at the finish line.")
            break
        else:
            print("Not a valid option, pick 1-5.")


main()